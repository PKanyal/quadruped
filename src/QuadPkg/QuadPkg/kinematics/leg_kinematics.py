"""
leg_kinematics.py -- closed-form kinematics of the 8-servo quadruped (numpy only, no ROS).

THE ROBOT (urdf/quadruped_cad.urdf, exported from chasis_asm.stp)
------------------------------------------------------------------
  * base_link frame:  +X = FORWARD, +Y = LEFT, +Z = UP   (ROS standard, REP-103)
  * 4 legs: fl, fr, rl, rr. Each leg moves only in its own side plane (no hip roll / abduction):
        {leg}_hip   thigh angle       (hip servo, direct drive)
        {leg}_knee  knee bend         (drive servo, through the crank/bellcrank/conrod linkage)
  * thigh = shin = 150 mm (axis to axis / knee to foot-ball centre), foot ball radius 11 mm.

JOINT ANGLES used everywhere outside this package's internals (/joint_command, /joint_states, Isaac):
  {leg}_hip  = 0 in the standing reference pose, + = leg swings FORWARD
  {leg}_knee = 0 in the standing reference pose, + = knee bends MORE (foot comes closer to the body)
  Reference pose: thigh 48 deg back from vertical, knee bent 96 deg, foot right under the hip axis.
  Same for all four legs (left and right legs are identical, not mirrored).
See kinematics/linkage.py for the absolute angles and the knee linkage.
"""
import math

import numpy as np

from QuadPkg.kinematics.linkage import (KNEE_MAX, KNEE_MIN, LEG_NAMES, REF_KNEE, REF_THIGH, KneeLinkage,
                                        read_cad_urdf, read_legs, rotate_xz, _link_origins)

# Hip travel allowed by the software (thigh angle from vertical, + = forward). The CAD has no
# end stops in it; these keep the thigh away from the body. Check on the real robot with
# `servo_tool jog` before widening them.
HIP_MIN = math.radians(-88.0)    # thigh 88 deg BACK  (q_hip = -40 deg)
HIP_MAX = math.radians(-3.0)     # thigh  3 deg back  (q_hip = +45 deg)


def joint_names(leg):
    return [f"{leg}_hip", f"{leg}_knee"]


class Leg:
    """One leg: FK / IK between foot position (base_link, metres) and [q_hip, q_knee] (rad)."""

    def __init__(self, geo):
        self.name = geo.name
        self.geo = geo
        self.linkage = KneeLinkage(geo)
        self.joint_names = joint_names(geo.name)
        self.hip = geo.hip.copy()
        self.L1, self.L2 = geo.L1, geo.L2
        self.plane_y = geo.plane_y
        self.lower = np.array([HIP_MIN - REF_THIGH, KNEE_MIN - REF_KNEE])
        self.upper = np.array([HIP_MAX - REF_THIGH, KNEE_MAX - REF_KNEE])
        self.neutral_foot = self.fk([0.0, 0.0])

    # absolute <-> joint
    @staticmethod
    def absolute(q):
        """[q_hip, q_knee] -> (phi_t, k) absolute (see linkage.py)."""
        return REF_THIGH + q[0], REF_KNEE + q[1]

    def fk(self, q):
        phi_t, k = self.absolute(q)
        x = self.L1 * math.sin(phi_t) + self.L2 * math.sin(phi_t + k)
        z = -self.L1 * math.cos(phi_t) - self.L2 * math.cos(phi_t + k)
        return np.array([self.hip[0] + x, self.plane_y, self.hip[2] + z])

    def ik(self, foot_target):
        """[q_hip, q_knee] that put the foot centre at foot_target (base_link). The y coordinate is
        ignored (the leg can't move sideways). Returns (angles, reachable). Out of reach / outside the
        limits / linkage near lock-up -> closest clipped pose and reachable=False (never nothing)."""
        x = float(foot_target[0]) - self.hip[0]
        z = float(foot_target[2]) - self.hip[2]
        d2 = x * x + z * z
        cos_k = (d2 - self.L1 ** 2 - self.L2 ** 2) / (2.0 * self.L1 * self.L2)
        reachable = True
        if not -1.0 <= cos_k <= 1.0:
            reachable = False
            cos_k = max(-1.0, min(1.0, cos_k))
        k = math.acos(cos_k)                          # knee-BACKWARD branch: shin turns forward
        a = math.atan2(x, -z)                         # foot direction from straight down
        phi_t = a - math.atan2(self.L2 * math.sin(k), self.L1 + self.L2 * math.cos(k))
        q = np.array([phi_t - REF_THIGH, k - REF_KNEE])
        q[0] = (q[0] + math.pi) % (2 * math.pi) - math.pi
        clipped = np.clip(q, self.lower, self.upper)
        if np.any(np.abs(clipped - q) > 1e-9):
            reachable = False
        if not self.linkage.healthy(*self.absolute(clipped)):
            reachable = False
        return clipped, reachable

    # servo side ------------------------------------------------------------
    def servo_angles(self, q):
        """[q_hip, q_knee] -> [hip servo, drive servo] angles (rad, 0 = reference pose,
        + = leg forward / knee bends more). None if the linkage can't reach it."""
        phi_t, k = self.absolute(q)
        c = self.linkage.crank_from_joint(phi_t, k)
        if c is None:
            return None
        return np.array([q[0], c - self.linkage.crank_ref])

    def joint_from_servo(self, s):
        """[hip servo, drive servo] -> [q_hip, q_knee]; None if impossible."""
        phi_t = REF_THIGH + s[0]
        k = self.linkage.knee_from_crank(phi_t, s[1] + self.linkage.crank_ref)
        return None if k is None else np.array([s[0], k - REF_KNEE])

    def healthy(self, q):
        q = np.asarray(q, dtype=float)
        return bool(np.all(q >= self.lower - 1e-9) and np.all(q <= self.upper + 1e-9)
                    and self.linkage.healthy(*self.absolute(q)))


class QuadKinematics:
    """The 4 legs + the mass model. `cad_urdf`: path or XML text of the CAD URDF (payload links
    may be merged in by description/robot_description.py -- they are fixed to base_link)."""

    def __init__(self, cad_urdf):
        geos = read_legs(cad_urdf)
        self.legs = {name: Leg(geos[name]) for name in LEG_NAMES}
        self.joint_names = [j for name in LEG_NAMES for j in self.legs[name].joint_names]
        self._read_masses(cad_urdf)

    # ------------------------------------------------------------------ IK / FK for all legs
    def solve(self, foot_targets):
        out, unreachable = {}, []
        for name, target in foot_targets.items():
            angles, ok = self.legs[name].ik(target)
            if not ok:
                unreachable.append(name)
            for jname, a in zip(self.legs[name].joint_names, angles):
                out[jname] = float(a)
        return out, unreachable

    def foot_positions(self, joint_angles):
        return {name: leg.fk([joint_angles.get(j, 0.0) for j in leg.joint_names])
                for name, leg in self.legs.items()}

    # ------------------------------------------------------------------ mass model
    def _read_masses(self, cad_urdf):
        root, _ = read_cad_urdf(cad_urdf)
        origins = _link_origins(root)
        self.inertials = {}
        for link in root.findall("link"):
            inertial = link.find("inertial")
            if inertial is None:
                continue
            o = inertial.find("origin")
            com = np.array([float(v) for v in o.get("xyz", "0 0 0").split()]) if o is not None else np.zeros(3)
            self.inertials[link.get("name")] = (float(inertial.find("mass").get("value")), com,
                                                origins[link.get("name")])

    @property
    def total_mass(self):
        return sum(m for m, _, _ in self.inertials.values())

    def center_of_mass(self, joint_angles):
        """(com xyz in base_link, total mass). Every linkage part is moved to its real position."""
        moving = {}
        for name, leg in self.legs.items():
            q = [joint_angles.get(j, 0.0) for j in leg.joint_names]
            rots = leg.linkage.link_rotations(*leg.absolute(q))
            if rots is None:                    # unreachable pose: fall back to the reference pose
                rots = leg.linkage.link_rotations(REF_THIGH, REF_KNEE)
            for part, (rot, origin2) in rots.items():
                moving[f"{name}_{part}"] = (rot, origin2, leg.hip)
        total_m, weighted = 0.0, np.zeros(3)
        for link, (mass, com_local, origin) in self.inertials.items():
            if link in moving:
                rot, o2, hip = moving[link]
                cxz = rotate_xz(np.array([com_local[0], com_local[2]]), rot)
                p = np.array([hip[0] + o2[0] + cxz[0], origin[1] + com_local[1], hip[2] + o2[1] + cxz[1]])
            elif link.endswith("_foot"):
                continue                        # 1 g placeholder, ignore
            else:
                p = origin + com_local          # base_link and payload: fixed to the body
            weighted += mass * p
            total_m += mass
        return weighted / total_m, total_m
