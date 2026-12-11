"""
mujoco_sim.py -- `ros2 run QuadPkg mujoco_sim`   (or: ros2 launch QuadPkg mujoco.launch.py)

MuJoCo stand-in for the real robot: it takes the place of hardware_bridge + ESP32 + servos.

    controller --/joint_command--> mujoco_sim --/joint_states, /clock--> controller

* Robot = urdf/quadruped_sim.urdf (serial legs, joint zero = standing) + config/payload.yaml,
  so mass and centre of mass match what the controller assumes.
* Each joint is a position servo with a torque limit and a slew limit (like hardware_bridge's
  max_velocity), so motion looks like the hobby servos rather than perfect motors.
* Publishes /clock -> run the controller with use_sim_time:=true (the launch file does).
* Opens the MuJoCo viewer (needs a display). headless:=true to run without a window.

Parameters
  kp, kv           servo stiffness [Nm/rad] / damping [Nm s/rad]
  max_torque       servo torque limit [Nm] at the joint
  max_velocity     joint slew limit [rad/s]  (hardware.yaml: max_velocity)
  friction         foot/floor sliding friction
  payload_file     "" = bare robot
  headless         true = no viewer window
  realtime         true = run at wall-clock speed (false = as fast as possible)
  stream_port      TCP port for remote viewers (0 = off). On your laptop:
                       python3 mujoco_remote_view.py <orin-ip>
                   (tools/mujoco_remote_view.py; laptop needs only `pip install mujoco`)
  stream_hz        frames per second sent to remote viewers
"""
import io
import math
import os
import socket
import struct
import tempfile
import threading
import time
import xml.etree.ElementTree as ET
import zipfile

import mujoco
import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

from QuadPkg.description.robot_description import default_paths, load_robot_xml
from QuadPkg.sim.display import LinkageDisplay

JOINTS = ["fl_hip", "fl_knee", "fr_hip", "fr_knee", "rl_hip", "rl_knee", "rr_hip", "rr_knee"]


def build_model(robot_xml, kp, kv, max_torque, friction, timestep, leg_collision=False):
    """URDF text -> MuJoCo model with floor, free base and 8 position servos."""
    tmp = tempfile.mkdtemp(prefix="quad_mj_")
    src = robot_xml
    # MuJoCo-specific compiler options go inside <robot>
    i = src.index(">", src.index("<robot")) + 1
    src = (src[:i] + '\n<mujoco><compiler balanceinertia="true" discardvisual="true" '
           'fusestatic="false"/></mujoco>' + src[i:])
    urdf_file = os.path.join(tmp, "q.urdf")
    with open(urdf_file, "w") as f:
        f.write(src)
    m = mujoco.MjModel.from_xml_path(urdf_file)
    xml_file = os.path.join(tmp, "q.xml")
    mujoco.mj_saveLastXML(xml_file, m)

    root = ET.parse(xml_file).getroot()
    ET.SubElement(root, "option", timestep=str(timestep), integrator="implicitfast")
    vis = ET.SubElement(root, "visual")
    ET.SubElement(vis, "headlight", ambient="0.4 0.4 0.4", diffuse="0.6 0.6 0.6")
    ET.SubElement(vis, "global", offwidth="1280", offheight="720")
    asset = root.find("asset")
    if asset is None:
        asset = ET.SubElement(root, "asset")
    ET.SubElement(asset, "texture", name="grid", type="2d", builtin="checker", width="512",
                  height="512", rgb1="0.25 0.28 0.32", rgb2="0.18 0.2 0.23")
    ET.SubElement(asset, "material", name="grid", texture="grid", texrepeat="8 8", reflectance="0.1")
    ET.SubElement(asset, "material", name="body", rgba="0.85 0.55 0.2 1")
    ET.SubElement(asset, "material", name="leg", rgba="0.3 0.3 0.35 1")

    world = root.find("worldbody")
    base = world.find("body")
    ET.SubElement(base, "freejoint", name="root")
    ET.SubElement(world, "geom", name="floor", type="plane", size="5 5 0.1", material="grid",
                  contype="0", conaffinity="1", friction=f"{friction} 0.005 0.0001")
    ET.SubElement(world, "light", pos="0 0 3", dir="0 0 -1", directional="true")
    for body in root.iter("body"):
        name = body.get("name", "")
        # The real robot stands on its foot balls. The thigh/shin collision shapes are rough convex
        # hulls whose undersides reach the floor too (they carried ~88% of the weight, dragging and
        # sliding), so by default only feet + body touch the floor.
        touches = name.endswith("_foot") or not name.endswith(("_thigh", "_shin")) or leg_collision
        for g in body.findall("geom"):
            g.set("contype", "1" if touches else "0")
            g.set("conaffinity", "0")
            g.set("friction", f"{friction} 0.005 0.0001")
    act = ET.SubElement(root, "actuator")
    for j in root.iter("joint"):
        if j.get("name") not in JOINTS:
            continue
        j.set("armature", "0.005")   # reflected inertia of a geared servo
        j.set("damping", "0.05")
        ET.SubElement(act, "position", name=j.get("name"), joint=j.get("name"),
                      kp=str(kp), kv=str(kv), forcerange=f"{-max_torque} {max_torque}")
    scene = os.path.join(tmp, "quad_scene.xml")
    ET.ElementTree(root).write(scene)
    return mujoco.MjModel.from_xml_path(scene), scene


def place_on_floor(model, data):
    """Lift the free base so the lowest geom just touches the floor (joint zero = standing)."""
    mujoco.mj_forward(model, data)
    lowest = math.inf
    for g in range(model.ngeom):
        if model.geom_bodyid[g] == 0 or model.geom_contype[g] == 0:
            continue
        if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE:
            lowest = min(lowest, data.geom_xpos[g][2] - model.geom_size[g][0])
        elif model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
            mid = model.geom_dataid[g]
            adr, n = model.mesh_vertadr[mid], model.mesh_vertnum[mid]
            v = model.mesh_vert[adr:adr + n] @ data.geom_xmat[g].reshape(3, 3).T + data.geom_xpos[g]
            lowest = min(lowest, v[:, 2].min())
    data.qpos[2] += 0.002 - lowest
    mujoco.mj_forward(model, data)


def export_scene_zip(scene):
    """Self-contained zip (scene.xml + meshes, relative paths) for remote viewers.
    scene = MJCF text or path; mesh files must be absolute paths."""
    root = ET.fromstring(scene) if scene.lstrip().startswith("<") else ET.parse(scene).getroot()
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
        for mesh in root.iter("mesh"):
            f = mesh.get("file")
            if f:
                name = f"{mesh.get('name') or os.path.basename(os.path.dirname(f))}_{os.path.basename(f)}"
                z.write(f, "meshes/" + name)
                mesh.set("file", name)
        comp = root.find("compiler")
        if comp is None:
            comp = ET.SubElement(root, "compiler")
        comp.set("meshdir", "meshes")
        # fixed timestamp: same model -> byte-identical zip (viewers compare it on reconnect)
        z.writestr(zipfile.ZipInfo("scene.xml", date_time=(2020, 1, 1, 0, 0, 0)),
                   ET.tostring(root, encoding="unicode"), zipfile.ZIP_DEFLATED)
    return buf.getvalue()


def _send_msg(sock, payload):
    sock.sendall(struct.pack("!I", len(payload)) + payload)


class StreamServer:
    """TCP server: each viewer gets the model once, then the newest qpos frames.

    Physics never waits on the network: a slow Wi-Fi client just skips frames.
    Protocol (all length-prefixed, big-endian uint32): [zip of the display scene] then repeated
    [float64 sim_time, float64 mocap_pos[n*3] + mocap_quat[n*4]]  (see display.py).
    """

    def __init__(self, port, scene_zip, logger):
        self.scene_zip, self.log = scene_zip, logger
        self.frame, self.seq = None, 0
        self.cv = threading.Condition()
        try:                                   # dual stack: IPv4 and IPv6 clients
            self.srv = socket.socket(socket.AF_INET6, socket.SOCK_STREAM)
            self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.srv.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 0)
            self.srv.bind(("::", port))
        except OSError:
            self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.srv.bind(("0.0.0.0", port))
        self.srv.listen(4)
        threading.Thread(target=self._accept, daemon=True).start()

    def push(self, t, values):
        with self.cv:
            self.frame = struct.pack("!d", t) + np.asarray(values, dtype=">f8").tobytes()
            self.seq += 1
            self.cv.notify_all()

    def _accept(self):
        while True:
            conn, addr = self.srv.accept()
            threading.Thread(target=self._client, args=(conn, addr), daemon=True).start()

    def _client(self, conn, addr):
        self.log.info(f"remote viewer connected from {addr[0]}")
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        try:
            _send_msg(conn, self.scene_zip)
            seen = -1
            while True:
                with self.cv:
                    self.cv.wait_for(lambda: self.seq != seen, timeout=1.0)
                    seen, frame = self.seq, self.frame
                if frame is not None:
                    _send_msg(conn, frame)
        except OSError:
            pass
        finally:
            conn.close()
            self.log.info(f"remote viewer {addr[0]} disconnected")


class MujocoSim(Node):
    def __init__(self):
        super().__init__("mujoco_sim")
        d = self.declare_parameter
        # 160 kg-cm servo: full 15.7 Nm within ~3 deg of error -> ~300 Nm/rad. Tested (physics only,
        # 0.25 m/s cmd): kp 60 / friction 0.9 -> 0.194 m/s, kp 300 / friction 1.2 -> 0.227 m/s
        d("kp", 300.0)
        d("kv", 5.0)
        d("max_torque", 15.0)
        d("max_velocity", 4.0)
        d("friction", 1.2)          # rubber foot on a hard floor
        d("timestep", 0.002)
        d("payload_file", default_paths(sim=True)[1])
        d("headless", False)
        d("realtime", True)
        d("leg_collision", False)   # true = thigh/shin hulls also touch the floor (old behaviour)
        d("stream_port", 9870)
        d("stream_hz", 60.0)
        P = lambda n: self.get_parameter(n).value  # noqa: E731

        robot_xml = load_robot_xml(None, P("payload_file"), absolute_meshes=True, sim=True)
        self.model, scene = build_model(robot_xml, P("kp"), P("kv"), P("max_torque"),
                                        P("friction"), P("timestep"), P("leg_collision"))
        self.data = mujoco.MjData(self.model)
        place_on_floor(self.model, self.data)
        self.jq = np.array([self.model.joint(j).qposadr[0] for j in JOINTS])
        self.jv = np.array([self.model.joint(j).dofadr[0] for j in JOINTS])
        self.act = np.array([self.model.actuator(j).id for j in JOINTS])
        self.target = np.zeros(len(JOINTS))
        self.sent = np.zeros(len(JOINTS))
        self.vmax = P("max_velocity")
        self.headless, self.realtime = P("headless"), P("realtime")
        self.lock = threading.Lock()
        # what you SEE: the full CAD robot incl. knee linkage, posed from the physics (display.py)
        self.disp = LinkageDisplay()
        self.update_display()
        self.stream, self.stream_dt = None, 1.0 / max(1.0, P("stream_hz"))
        if P("stream_port"):
            try:
                self.stream = StreamServer(P("stream_port"), export_scene_zip(self.disp.xml), self.get_logger())
                self.get_logger().info(f"remote viewers: python3 mujoco_remote_view.py <this-ip> "
                                       f"--port {P('stream_port')}")
            except OSError as e:
                self.get_logger().warn(f"remote viewer server off ({e})")

        self.create_subscription(JointState, "/joint_command", self.on_cmd, 10)
        self.js_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.clock_pub = self.create_publisher(Clock, "/clock", 10)
        self.pose_pub = self.create_publisher(PoseStamped, "/sim/base_pose", 10)
        self.get_logger().info(
            f"MuJoCo {mujoco.__version__}: {scene}  mass {sum(self.model.body_mass):.3f} kg, "
            f"base at {self.data.qpos[2] * 1000:.0f} mm. Waiting for /joint_command ...")

    def on_cmd(self, msg):
        with self.lock:
            for name, pos in zip(msg.name, msg.position):
                if name in JOINTS:
                    self.target[JOINTS.index(name)] = pos

    def update_display(self):
        joints = dict(zip(JOINTS, self.data.qpos[self.jq]))
        self.disp.update(self.data.qpos[:3], self.data.qpos[3:7], joints)

    def stamp(self):
        t = self.data.time
        return Time(sec=int(t), nanosec=int((t % 1.0) * 1e9))

    def publish(self):
        st = self.stamp()
        self.clock_pub.publish(Clock(clock=st))
        js = JointState()
        js.header.stamp = st
        js.name = JOINTS
        js.position = self.data.qpos[self.jq].tolist()
        js.velocity = self.data.qvel[self.jv].tolist()
        self.js_pub.publish(js)
        ps = PoseStamped()
        ps.header.stamp, ps.header.frame_id = st, "world"
        p, q = self.data.qpos[:3], self.data.qpos[3:7]
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, p)
        ps.pose.orientation.w, ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z = \
            map(float, q)
        self.pose_pub.publish(ps)

    def run(self):
        """Physics loop (main thread). Publishes at 200 Hz of sim time."""
        dt = self.model.opt.timestep
        pub_every = max(1, int(round(0.005 / dt)))
        viewer = None
        if not self.headless:
            from mujoco import viewer as mj_viewer
            viewer = mj_viewer.launch_passive(self.disp.model, self.disp.data)
            viewer.cam.distance, viewer.cam.elevation, viewer.cam.azimuth = 0.9, -20, 135
        wall0, sim0, step = time.monotonic(), self.data.time, 0
        self.behind_count, self.behind_logged = 0, time.monotonic()
        next_stream = 0.0
        while rclpy.ok() and (viewer is None or viewer.is_running()):
            with self.lock:
                tgt = self.target.copy()
            self.sent += np.clip(tgt - self.sent, -self.vmax * dt, self.vmax * dt)
            self.data.ctrl[self.act] = self.sent
            mujoco.mj_step(self.model, self.data)
            step += 1
            if step % pub_every == 0:
                self.publish()
                if self.data.time >= next_stream and (self.stream is not None or viewer is not None):
                    next_stream = self.data.time + self.stream_dt
                    self.update_display()
                    if self.stream is not None:
                        self.stream.push(self.data.time, self.disp.frame())
                if viewer is not None:
                    viewer.cam.lookat[:] = self.data.qpos[:3]
                    viewer.sync()
                if self.realtime:
                    ahead = (self.data.time - sim0) - (time.monotonic() - wall0)
                    if ahead > 0:
                        time.sleep(ahead)
                    elif ahead < -0.02:
                        # Fell behind (CPU busy). Do NOT race to catch up: a burst of sim time would
                        # look to the controller like /cmd_vel went silent -> cmd_timeout -> it stops
                        # and restarts walking (WALK/STAND flapping). Just slow down instead.
                        wall0, sim0 = time.monotonic(), self.data.time
                        self.behind_count += 1
                        now = time.monotonic()
                        if now - self.behind_logged > 10.0:
                            self.get_logger().warn(
                                f"sim slower than real time ({self.behind_count} slips in the last "
                                f"{now - self.behind_logged:.0f} s) -- Orin busy? motion is slow-mo, "
                                "not wrong")
                            self.behind_logged, self.behind_count = now, 0
        if viewer is not None:
            viewer.close()


def _spin(node):
    try:
        rclpy.spin(node)
    except Exception:       # ExternalShutdownException on Ctrl-C / window closed
        pass


def another_sim_running(node, wait=1.5):
    """True if some other node already publishes /clock (a second sim / Isaac / rosbag)."""
    t = time.monotonic()
    while time.monotonic() - t < wait:
        rclpy.spin_once(node, timeout_sec=0.1)     # give DDS discovery a moment
        if node.count_publishers("/clock") > 1:     # 1 = our own publisher
            return True
    return False


def main(args=None):
    rclpy.init(args=args)
    node = MujocoSim()
    if another_sim_running(node):
        node.get_logger().error(
            "another simulator is already publishing /clock on this ROS network (ROS_DOMAIN_ID). "
            "Two sims = two clocks + two controllers fighting -> robot stutters WALK/STAND. "
            "Stop the other one first (Ctrl-C in its terminal, or: pkill -f mujoco_sim).")
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(1)
    spin = threading.Thread(target=_spin, args=(node,), daemon=True)
    spin.start()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
