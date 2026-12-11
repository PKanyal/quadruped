"""
display.py -- draw the REAL robot (CAD meshes incl. the knee linkage) for the MuJoCo sim.

The physics model is the serial sim URDF: hip + knee joint per leg, the linkage (crank, coupler,
bellcrank, conrod) is only lumped mass there. To SEE the linkage move, this module builds a second,
display-only MuJoCo model from urdf/quadruped_cad.urdf in which every CAD link is a free "mocap"
body (no physics), and places each one every frame from the physics state:

    physics base pose + (hip, knee) per leg
        -> KneeLinkage.link_rotations(phi_t, k)       (the same maths as the hardware bridge)
        -> pose of thigh, shin, crank, coupler, bellcrank, conrod

So the loops close exactly like on the real robot; `loop_error()` checks it.
"""
import math
import os
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from QuadPkg.description.robot_description import default_paths
from QuadPkg.kinematics.linkage import (LEG_NAMES, REF_KNEE, REF_THIGH, KneeLinkage, _LOOP_RE,
                                        _floats, _link_origins, read_cad_urdf, read_legs)

LEG_PARTS = ("thigh", "shin", "crank", "coupler", "bellcrank", "conrod")
COLORS = {                      # rgba per part (CAD colours are all grey)
    "base_link": "0.95 0.6 0.2 1",
    "thigh": "0.28 0.28 0.33 1",
    "shin": "0.72 0.74 0.78 1",
    "crank": "0.2 0.45 0.85 1",
    "coupler": "0.85 0.85 0.88 1",
    "bellcrank": "0.85 0.25 0.25 1",
    "conrod": "0.6 0.62 0.66 1",
}


def ry_ccw(theta):
    """Rotation that turns the (x, z) plane counter-clockwise by theta (= about -Y)."""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, 0.0, -s], [0.0, 1.0, 0.0], [s, 0.0, c]])


def quat_to_mat(q):
    m = np.zeros(9)
    mujoco.mju_quat2Mat(m, np.asarray(q, dtype=float))
    return m.reshape(3, 3)


def mat_to_quat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.ascontiguousarray(R, dtype=float).reshape(9))
    return q


class LinkageDisplay:
    """Display-only model of the full CAD robot, posed from the physics state."""

    def __init__(self, cad_urdf=None, floor_friction=0.9):
        cad_urdf = cad_urdf or default_paths(sim=False)[0]
        self.cad_urdf = cad_urdf
        root, text = read_cad_urdf(cad_urdf)
        self.org = _link_origins(root)                       # link frame origins at the CAD pose
        geos = read_legs(cad_urdf)
        self.linkage = {leg: KneeLinkage(geos[leg]) for leg in LEG_NAMES}
        self.hip = {leg: geos[leg].hip for leg in LEG_NAMES}
        mesh_dir = os.path.dirname(os.path.abspath(cad_urdf))
        self.loops = [(l1, _floats(x1), l2, _floats(x2)) for _, l1, x1, l2, x2 in _LOOP_RE.findall(text)]

        # ---- one mocap body per CAD link that has a visual mesh; base_link first
        links = []
        for link in root.findall("link"):
            mesh = link.find("visual/geometry/mesh")
            if mesh is not None:
                links.append((link.get("name"), os.path.normpath(os.path.join(mesh_dir, mesh.get("filename")))))
        links.sort(key=lambda x: x[0] != "base_link")
        self.links = [n for n, _ in links]

        mj = ET.Element("mujoco", model="quadruped_display")
        ET.SubElement(mj, "compiler", angle="radian")
        ET.SubElement(mj, "option", timestep="0.01")
        vis = ET.SubElement(mj, "visual")
        ET.SubElement(vis, "headlight", ambient="0.4 0.4 0.4", diffuse="0.6 0.6 0.6")
        ET.SubElement(vis, "global", offwidth="1280", offheight="720")
        asset = ET.SubElement(mj, "asset")
        ET.SubElement(asset, "texture", name="grid", type="2d", builtin="checker", width="512",
                      height="512", rgb1="0.25 0.28 0.32", rgb2="0.18 0.2 0.23")
        ET.SubElement(asset, "material", name="grid", texture="grid", texrepeat="8 8", reflectance="0.1")
        world = ET.SubElement(mj, "worldbody")
        ET.SubElement(world, "light", pos="0 0 3", dir="0 0 -1", directional="true")
        ET.SubElement(world, "geom", name="floor", type="plane", size="5 5 0.1", material="grid")
        for name, path in links:
            ET.SubElement(asset, "mesh", name=name, file=path)
            part = name if name == "base_link" else name.split("_", 1)[1]
            body = ET.SubElement(world, "body", name=name, mocap="true")
            ET.SubElement(body, "geom", type="mesh", mesh=name, contype="0", conaffinity="0",
                          rgba=COLORS.get(part, "0.6 0.6 0.6 1"))
        self.xml = ET.tostring(mj, encoding="unicode")
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data = mujoco.MjData(self.model)
        self.mocap = {n: self.model.body(n).mocapid[0] for n in self.links}

    # ------------------------------------------------------------------ posing
    def link_poses(self, joints):
        """joints: {joint_name: angle} (fl_hip, fl_knee, ... as in /joint_command).
        Returns {link: (p, R)} in base_link (CAD link frames). Unreachable legs keep the ref pose."""
        out = {"base_link": (np.zeros(3), np.eye(3))}
        for leg in LEG_NAMES:
            phi_t = REF_THIGH + joints.get(f"{leg}_hip", 0.0)
            k = REF_KNEE + joints.get(f"{leg}_knee", 0.0)
            rots = self.linkage[leg].link_rotations(phi_t, k)
            if rots is None:
                rots = self.linkage[leg].link_rotations(REF_THIGH, REF_KNEE)
            hip = self.hip[leg]
            for part, (rot, o2) in rots.items():
                name = f"{leg}_{part}"
                p = np.array([hip[0] + o2[0], self.org[name][1], hip[2] + o2[1]])
                out[name] = (p, ry_ccw(rot))
        return out

    def update(self, base_pos, base_quat, joints):
        """Pose every link in the world from the physics base pose and joint angles."""
        Rb = quat_to_mat(base_quat)
        pb = np.asarray(base_pos, dtype=float)
        poses = self.link_poses(joints)
        for name, i in self.mocap.items():
            p, R = poses.get(name, (self.org.get(name, np.zeros(3)), np.eye(3)))
            self.data.mocap_pos[i] = pb + Rb @ p
            self.data.mocap_quat[i] = mat_to_quat(Rb @ R)
        mujoco.mj_forward(self.model, self.data)

    def frame(self):
        """Flat array streamed to remote viewers: mocap_pos (n*3) then mocap_quat (n*4)."""
        return np.concatenate([self.data.mocap_pos.ravel(), self.data.mocap_quat.ravel()])

    # ------------------------------------------------------------------ checks
    def loop_error(self, joints):
        """Largest gap [m] (in the x-z plane) between the two halves of any closed loop."""
        poses = self.link_poses(joints)
        worst = 0.0
        for l1, x1, l2, x2 in self.loops:
            if l1 not in poses or l2 not in poses:
                continue
            a = poses[l1][0] + poses[l1][1] @ x1
            b = poses[l2][0] + poses[l2][1] @ x2
            worst = max(worst, float(np.hypot(a[0] - b[0], a[2] - b[2])))
        return worst
