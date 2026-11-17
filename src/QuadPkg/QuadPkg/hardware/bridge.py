"""
bridge.py -- ROS 2 node "hardware_bridge" (real robot only; runs on the Jetson / your laptop).

    quad_controller --/joint_command--> [hardware_bridge] ==USB==> ESP32 ==8 GPIO PWM==> 8 servos
    quad_controller <--/joint_states--- [hardware_bridge]   (ESTIMATE: the servos report nothing)

What it does every tick (rate_hz, 50 Hz):
  1. /joint_command (fl_hip, fl_knee, ... rad) -> clamp to the joint limits
  2. per leg: refuse poses where the knee linkage would lock up (keep that leg's last good pose)
  3. joint angles -> SERVO angles through the knee linkage (drive servo != knee angle!)
  4. slew-rate limit in SERVO space (max_velocity rad/s; slower right after enabling)
  5. servo angles -> pulse widths (center_us + offset_us + direction * angle * us_per_deg) -> ESP32

NO FEEDBACK -- what that means for safety
  * /joint_states is what the bridge LAST SENT, converted back to joint angles. It is NOT measured.
    If a leg is blocked, stalled or knocked, nobody knows. Watch the robot, not the numbers.
  * At power-up the bridge cannot know where the legs are. It ASSUMES they are in `start_pose`
    (default: the crouch the robot is parked in). When you enable (M in teleop), the servos jump
    at full speed from wherever they really are to start_pose, then glide to the controller's pose
    at enable_velocity. So: before pressing M, put the legs (roughly) in the start pose.
  * After motors OFF (K) the robot goes limp and the legs end up anywhere: the bridge forgets the
    pose and assumes start_pose again. Re-park the robot before the next M.
  * Motors are refused until `calibrated: true` in hardware.yaml (servo_tool calib sets it).

Subscribes   /joint_command  sensor_msgs/JointState     /quad/enable  std_msgs/Bool
Publishes    /joint_states   sensor_msgs/JointState  (estimate, see above)
             /quad/motors_enabled std_msgs/Bool,  /quad/battery_voltage std_msgs/Float32 (if wired)
             /debug/servo_command diagnostic_msgs/DiagnosticArray  per servo: wish -> limits -> slew -> us
             /debug/joint_sent    sensor_msgs/JointState  SERVO angles sent, every tick (for plotting)
"""
import math
import os
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32

from QuadPkg.description.robot_description import load_robot_xml
from QuadPkg.hardware.esp32_link import Esp32Link
from QuadPkg.hardware.servo_map import (DEFAULT_PINS, JOINT_ORDER, SERVO_ORDER, ServoMap, joints_to_servos,
                                        servos_to_joints, start_pose_joints)
from QuadPkg.kinematics.leg_kinematics import QuadKinematics
from QuadPkg.kinematics.linkage import LEG_NAMES


class HardwareBridge(Node):
    def __init__(self):
        super().__init__("hardware_bridge")
        from QuadPkg.description.robot_description import share_dir
        share = share_dir()
        decl = self.declare_parameter
        decl("urdf_path", os.path.join(share, "urdf", "quadruped_cad.urdf"))
        decl("port", "/dev/ttyUSB0")
        decl("baud", 921600)
        decl("state_hz", 20)
        decl("watchdog_ms", 500)
        decl("watchdog_outputs_off", False)
        decl("pwm_hz", 50)
        decl("gpio_pin", DEFAULT_PINS)
        decl("direction", [1.0] * 8)
        decl("offset_us", [0] * 8)
        decl("center_us", 1500.0)
        decl("us_per_deg", 7.407)
        decl("pulse_min_us", 500)
        decl("pulse_max_us", 2500)
        decl("calibrated", False)
        decl("start_pose", "sit")
        decl("rate_hz", 50.0)
        decl("max_velocity", 4.0)
        decl("enable_velocity", 0.5)
        decl("enable_ramp_time", 5.0)
        decl("auto_enable", False)
        decl("outputs_off_on_exit", False)
        decl("min_voltage", 0.0)
        decl("debug_topics", True)
        decl("debug_rate_hz", 10.0)
        P = lambda n: self.get_parameter(n).value  # noqa: E731
        self.P = P

        self.map = ServoMap(P("gpio_pin"), P("direction"), P("offset_us"), P("center_us"), P("us_per_deg"),
                            P("pulse_min_us"), P("pulse_max_us"))
        self.kin = QuadKinematics(load_robot_xml(P("urdf_path"), ""))
        self.lower = np.concatenate([self.kin.legs[leg].lower for leg in LEG_NAMES])
        self.upper = np.concatenate([self.kin.legs[leg].upper for leg in LEG_NAMES])
        self.s_lo, self.s_hi = self.map.angle_limits()

        sp = P("start_pose")
        self.start_q = start_pose_joints(self.kin, sp)
        self.start_s, bad = joints_to_servos(self.kin, self.start_q)
        if bad:
            raise RuntimeError(f"start_pose {sp} is not reachable for legs {bad}")

        # ---------- connect ----------
        self.link = Esp32Link(P("port"), int(P("baud")), log=self.get_logger().info)
        hello = self.link.hello(timeout=4.0)
        if hello is None:
            raise RuntimeError(f"No answer from the ESP32 on {P('port')} @ {P('baud')} baud. Flashed "
                               "firmware/esp32_pwm_bridge? Right port? (ls /dev/ttyUSB* /dev/ttyACM*)")
        self.get_logger().info(f"ESP32 firmware v{hello[1]} (protocol v{hello[0]}) on {P('port')}")
        r = self.link.configure(self.map.pins, int(P("pwm_hz")), int(P("state_hz")), int(P("watchdog_ms")),
                                bool(P("watchdog_outputs_off")), self.map.pulse_min, self.map.pulse_max)
        if r is None or not r[0]:
            bad_pins = [] if r is None else [f"{SERVO_ORDER[i]}=GPIO{self.map.pins[i]}" for i in r[1] if i < 8]
            raise RuntimeError(f"ESP32 refused the pin list {self.map.pins}: {bad_pins or 'no answer'} "
                               "(GPIO 6-11 = flash, 34-39 = input only, 1/3 = USB serial)")
        self.get_logger().info("pins: " + ", ".join(f"{n}=GPIO{p}" for n, p in zip(SERVO_ORDER, self.map.pins)))

        # ---------- state ----------
        self.target_q = None                  # latest /joint_command (JOINT_ORDER)
        self.good_s = self.start_s.copy()     # last reachable servo goal, per leg
        self.sent_s = self.start_s.copy()     # servo angles last sent (= the ESTIMATE of the pose)
        self.enabled = False
        self.enabled_at = None
        self.n_refused = {leg: 0 for leg in LEG_NAMES}
        self.dbg = {}

        # ---------- ROS ----------
        self.js_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.en_pub = self.create_publisher(Bool, "/quad/motors_enabled", 10)
        self.volt_pub = self.create_publisher(Float32, "/quad/battery_voltage", 10)
        self.create_subscription(JointState, "/joint_command", self.on_command, 10)
        self.create_subscription(Bool, "/quad/enable", self.on_enable, 10)
        if P("debug_topics"):
            self.dbg_cmd_pub = self.create_publisher(DiagnosticArray, "/debug/servo_command", 10)
            self.dbg_sent_pub = self.create_publisher(JointState, "/debug/joint_sent", 10)
            self.create_timer(1.0 / max(0.5, float(P("debug_rate_hz"))), self.publish_debug)
        self.dt = 1.0 / float(P("rate_hz"))
        self.create_timer(self.dt, self.tick)
        self.create_timer(1.0, self.health)
        if P("auto_enable"):
            self.create_timer(2.0, self._auto_enable_once)
        if not P("calibrated"):
            self.get_logger().warn("hardware.yaml says calibrated: false -> motors will NOT enable. "
                                   "Do docs/05 steps 3-6 (servo_tool center / calib) first.")
        self.get_logger().info(f"assuming the legs start in start_pose '{sp}'. Motors OFF until M in teleop "
                               "(or: ros2 topic pub --once /quad/enable std_msgs/msg/Bool \"{data: true}\")")

    def _auto_enable_once(self):
        if not self.enabled:
            self.on_enable(Bool(data=True))

    # ---------------- callbacks ----------------
    def on_command(self, msg):
        lookup = dict(zip(msg.name, msg.position))
        if all(j in lookup for j in JOINT_ORDER):
            self.target_q = np.array([lookup[j] for j in JOINT_ORDER])

    def on_enable(self, msg):
        if msg.data:
            if self.enabled:
                return
            if not self.P("calibrated"):
                self.get_logger().error("refusing to enable: calibrated: false in hardware.yaml")
                return
            self.sent_s = self.start_s.copy()          # we ASSUME the robot is parked in start_pose
            self.link.set_pulses(self.map.angle_to_pulse(self.sent_s).tolist())
            time.sleep(0.05)
            r = self.link.outputs(True)
            if r is None or not r[0]:
                self.get_logger().error(f"ESP32 did not switch the outputs on ({r})")
                return
            self.enabled, self.enabled_at = True, self.get_clock().now()
            self.get_logger().info("motors ENABLED: legs jump to start_pose, then glide to the controller's pose")
        else:
            self.link.outputs(False)
            self.enabled = False
            self.sent_s = self.start_s.copy()          # limp: real pose unknown from now on
            self.good_s = self.start_s.copy()
            self.get_logger().warn("motors OFF (limp). Re-park the robot in start_pose before enabling again.")
        self.en_pub.publish(Bool(data=self.enabled))

    # ---------------- main loop ----------------
    def tick(self):
        # 1) goal in servo space (per leg: keep the last good one if the new one is unsafe)
        clamped = None
        if self.target_q is not None:
            clamped = np.clip(self.target_q, self.lower, self.upper)
            s, bad = joints_to_servos(self.kin, clamped)
            for i, leg in enumerate(LEG_NAMES):
                if leg in bad:
                    self.n_refused[leg] += 1
                else:
                    self.good_s[2 * i:2 * i + 2] = s[2 * i:2 * i + 2]
        goal = np.clip(self.good_s, self.s_lo, self.s_hi)

        # 2) slew limit + send
        if self.enabled and self.target_q is not None:
            since = (self.get_clock().now() - self.enabled_at).nanoseconds * 1e-9
            vmax = self.P("enable_velocity") if since < self.P("enable_ramp_time") else self.P("max_velocity")
            want = goal - self.sent_s
            step = np.clip(want, -vmax * self.dt, vmax * self.dt)
            self.sent_s = self.sent_s + step
            pulses = self.map.angle_to_pulse(self.sent_s)
            self.link.set_pulses(pulses.tolist())
            self.dbg = dict(target=self.target_q.copy(), clamped=clamped, goal=goal.copy(), pulses=pulses,
                            slewed=np.abs(want - step) > 1e-9, vmax=vmax)
            if self.P("debug_topics"):
                js = JointState()
                js.header.stamp = self.get_clock().now().to_msg()
                js.name = list(SERVO_ORDER)
                js.position = self.sent_s.tolist()
                self.dbg_sent_pub.publish(js)
        else:
            self._idle = getattr(self, "_idle", 0) + 1
            if self._idle % 10 == 0:
                self.link.heartbeat()                 # keeps the ESP32 watchdog quiet

        # 3) estimated joint states (what we sent, back through the linkage)
        q = servos_to_joints(self.kin, self.sent_s)
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(JOINT_ORDER)
        js.position = np.nan_to_num(q).tolist()
        self.js_pub.publish(js)

    def health(self):
        refused = {leg: n for leg, n in self.n_refused.items() if n}
        if refused:
            self.get_logger().warn(f"commands refused (knee linkage would lock up / out of range): {refused}",
                                   throttle_duration_sec=5.0)
            self.n_refused = {leg: 0 for leg in LEG_NAMES}
        st = self.link.state
        age = time.monotonic() - self.link.state_time if self.link.state_time else math.inf
        if age > 1.0:
            self.get_logger().warn(f"no STATE from the ESP32 for {age:.1f} s (USB cable? reset?)",
                                   throttle_duration_sec=5.0)
        elif st is not None:
            if self.enabled and not all(st.outputs[:8]):
                self.get_logger().error("ESP32 reports outputs OFF while enabled (watchdog / reset?) -> disabling")
                self.on_enable(Bool(data=False))
            if st.watchdog:
                self.get_logger().warn("ESP32 watchdog fired (USB link was silent)", throttle_duration_sec=5.0)
            if st.vbat > 0.0:
                self.volt_pub.publish(Float32(data=float(st.vbat)))
                if st.vbat < self.P("min_voltage"):
                    self.get_logger().warn(f"LOW BATTERY: {st.vbat:.1f} V", throttle_duration_sec=10.0)
        self.en_pub.publish(Bool(data=self.enabled))

    # ---------------- debug (for humans) ----------------
    def publish_debug(self):
        deg = math.degrees
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        q_now = servos_to_joints(self.kin, self.sent_s)
        for i, name in enumerate(SERVO_ORDER):
            st = DiagnosticStatus(name=name, hardware_id=f"GPIO {self.map.pins[i]}")
            joint = JOINT_ORDER[i]
            if self.enabled and self.dbg:
                d = self.dbg
                lim = abs(d["clamped"][i] - d["target"][i]) > 1e-6
                st.level = DiagnosticStatus.WARN if lim else DiagnosticStatus.OK
                st.message = (f"{joint} {deg(d['target'][i]):+.1f} deg -> servo {deg(self.sent_s[i]):+.1f} deg"
                              f" = {d['pulses'][i]:.0f} us" + ("  [LIMIT]" if lim else "")
                              + ("  [slew]" if d["slewed"][i] else ""))
                st.values = [KeyValue(key=k, value=v) for k, v in dict(
                    joint=joint, controller_target_deg=f"{deg(d['target'][i]):+.2f}",
                    after_limits_deg=f"{deg(d['clamped'][i]):+.2f}",
                    estimated_joint_deg=f"{deg(q_now[i]):+.2f}",
                    servo_goal_deg=f"{deg(d['goal'][i]):+.2f}", servo_sent_deg=f"{deg(self.sent_s[i]):+.2f}",
                    pulse_us=f"{d['pulses'][i]:.0f}", clamped_by_limit=str(lim),
                    slew_limited=str(bool(d["slewed"][i])), slew_limit_deg_s=f"{deg(d['vmax']):.0f}").items()]
            else:
                st.level = DiagnosticStatus.WARN
                why = "motors OFF (press M in teleop)" if not self.enabled else "no /joint_command yet"
                st.message = f"NOT SENDING: {why}"
                st.values = [KeyValue(key="servo_sent_deg", value=f"{deg(self.sent_s[i]):+.2f}"),
                             KeyValue(key="estimated_joint_deg", value=f"{deg(q_now[i]):+.2f}")]
            arr.status.append(st)
        self.dbg_cmd_pub.publish(arr)

    def shutdown(self):
        try:
            if self.P("outputs_off_on_exit"):
                self.link.outputs(False)
            self.link.close()
        except Exception:  # noqa: BLE001
            pass


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = HardwareBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
