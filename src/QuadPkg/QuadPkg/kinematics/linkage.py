"""
linkage.py -- geometry of ONE leg of the new (8-servo, linkage-knee) quadruped. numpy only, no ROS.

WHY THIS FILE EXISTS
--------------------
Every leg has TWO servos, both bolted to the body:

    HIP servo   : turns the thigh directly (servo disc = thigh, on the hip axis)
    DRIVE servo : turns the knee REMOTELY, through two 4-bar loops:

        drive servo -> crank -> coupler -> bellcrank (spins on the HIP axis) -> conrod -> shin

So the knee angle is NOT a servo angle. It depends on the drive servo AND on the hip servo
(the conrod is anchored on the bellcrank, which sits on the hip axis, not on the thigh).
The controller thinks in (hip, knee); the servos need (hip, drive). This file converts
between the two, exactly, using the closed loops stored in the CAD URDF.

URDF cannot describe closed loops, so the CAD export (urdf/quadruped_cad.urdf) writes them as
comments:   <!-- LOOP fl_loop_conrod_shin: revolute about y joining link A at xyz=... and link B ... -->
We read those comments. Re-export the CAD -> everything here updates by itself.

ANGLE CONVENTIONS (side plane of the leg: x = forward, z = up, metres, relative to the hip axis)
----------------------------------------------------------------------------------------------
  thigh  phi_t  direction hip -> knee,  measured from STRAIGHT DOWN, + = toward the FRONT
  shin   phi_s  direction knee -> foot, measured from STRAIGHT DOWN, + = toward the FRONT
  knee   k      = phi_s - phi_t   (how much the knee is bent; > 0 for these knee-backward legs)
  crank  c      direction drive axis -> crank pin, polar angle atan2(z, x).
                + = the way that bends the knee MORE (same sense as phi_t / k)

  All of these turn the same way: about the robot's -Y axis (= counter-clockwise when you look at
  the robot from its RIGHT side with the nose pointing right).

REFERENCE ("ZERO") POSE -- the standing pose, identical for all four legs
-------------------------------------------------------------------------
  thigh 48 deg BACK from vertical, knee bent 96 deg  ->  foot exactly below the hip axis,
  hip axis -> foot-ball centre = 2 * 0.150 * cos(48 deg) = 200.7 mm  (foot bottom 211.7 mm below the axis).

  * The controller / Isaac joints  {leg}_hip, {leg}_knee  are 0 in this pose.
  * Both servos are at their CENTRE pulse (1500 us) in this pose (after calibration).
  It sits in the middle of everything the gait needs (hip 11..91 deg back, crank -17..91 deg),
  so +-55 deg of servo travel covers walking even with a 180 deg servo.
"""
import math
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

import numpy as np

LEG_NAMES = ("fl", "fr", "rl", "rr")

REF_THIGH = math.radians(-48.0)   # phi_t of the reference (zero / standing) pose
REF_KNEE = math.radians(96.0)     # k     of the reference pose

# the 4-bar loops lock up ("toggle") at knee ~47 and ~134 deg; stay away from that
KNEE_MIN = math.radians(52.0)
KNEE_MAX = math.radians(130.0)
MIN_TRANSMISSION = math.radians(15.0)   # warn/refuse if a loop gets closer than this to a straight line


# --------------------------------------------------------------------------- 2-D helpers
def _ang(v):
    return math.atan2(v[1], v[0])


def _pol(a, r):
    return np.array([r * math.cos(a), r * math.sin(a)])


def _rot(v, a):
    c, s = math.cos(a), math.sin(a)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


def _circles(c0, r0, c1, r1, side):
    """Intersection of circle(c0, r0) and circle(c1, r1). `side` (+1/-1) picks one of the two
    points (left/right of the line c0 -> c1). None if the circles don't meet (= linkage can't close)."""
    d = c1 - c0
    dist = float(np.hypot(d[0], d[1]))
    if dist < 1e-12:
        return None
    a = (r0 * r0 - r1 * r1 + dist * dist) / (2.0 * dist)
    h2 = r0 * r0 - a * a
    if h2 < 0.0:
        return None
    mid = c0 + a * d / dist
    perp = np.array([-d[1], d[0]]) / dist
    return mid + side * math.sqrt(h2) * perp


def _side(c0, c1, p):
    """Which side of the line c0 -> c1 the point p is on (+1 left / -1 right)."""
    d, e = c1 - c0, p - c0
    return 1.0 if d[0] * e[1] - d[1] * e[0] >= 0.0 else -1.0


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def down_angle_to_polar(phi):
    """'from straight down, + = forward' -> polar atan2(z, x)."""
    return phi - math.pi / 2.0


def polar_to_down_angle(a):
    return _wrap(a + math.pi / 2.0)


# --------------------------------------------------------------------------- URDF reading
def _floats(s):
    return np.array([float(v) for v in s.split()])


def read_cad_urdf(source):
    """Parse the CAD URDF (file path or XML text). Returns (root, text)."""
    text = source if source.lstrip().startswith("<") else open(source, encoding="utf-8").read()
    return ET.fromstring(text), text


def _link_origins(root):
    """Position of every link frame in base_link at the CAD pose (all joint rpy must be 0)."""
    parent_of, xyz_of = {}, {}
    for j in root.findall("joint"):
        o = j.find("origin")
        rpy = _floats(o.get("rpy", "0 0 0")) if o is not None else np.zeros(3)
        if np.any(np.abs(rpy) > 1e-9):
            raise ValueError(f"joint {j.get('name')}: rpy {rpy} -- the CAD URDF must have all rpy = 0 "
                             "(use urdf/quadruped_cad.urdf, not the generated sim URDF)")
        child = j.find("child").get("link")
        parent_of[child] = j.find("parent").get("link")
        xyz_of[child] = _floats(o.get("xyz", "0 0 0")) if o is not None else np.zeros(3)
    out = {}

    def pos(link):
        if link not in out:
            out[link] = np.zeros(3) if link not in parent_of else pos(parent_of[link]) + xyz_of[link]
        return out[link]

    for link in root.findall("link"):
        pos(link.get("name"))
    return out


_LOOP_RE = re.compile(r'LOOP (\w+): revolute about y joining link (\w+) at xyz="([^"]+)" '
                      r'and link (\w+) at xyz="([^"]+)"')


@dataclass
class LegGeometry:
    """Everything about one leg, taken from the CAD URDF. Planar points are (x, z) relative to the
    hip axis, at the pose stored in the CAD file (each leg was exported in a different pose)."""
    name: str
    hip: np.ndarray            # 3-D hip axis point in base_link
    plane_y: float             # y of the leg plane (= foot y) in base_link
    foot_radius: float
    pts: dict                  # 'K','D','P','Q','C','S','F' at the CAD pose (2-D, rel. hip)
    link_y: dict = field(default_factory=dict)   # y of each link frame (for the centre of mass)

    @property
    def L1(self):
        return float(np.linalg.norm(self.pts["K"]))

    @property
    def L2(self):
        return float(np.linalg.norm(self.pts["F"] - self.pts["K"]))

    @property
    def cad_thigh(self):       # phi_t of the CAD pose
        return polar_to_down_angle(_ang(self.pts["K"]))

    @property
    def cad_shin(self):        # phi_s of the CAD pose
        return polar_to_down_angle(_ang(self.pts["F"] - self.pts["K"]))


def read_legs(source):
    """CAD URDF -> {leg: LegGeometry}."""
    root, text = read_cad_urdf(source)
    org = _link_origins(root)
    loops = {}
    for name, l1, x1, l2, x2 in _LOOP_RE.findall(text):
        loops[name] = (org[l1] + _floats(x1), org[l2] + _floats(x2))
    legs = {}
    for leg in LEG_NAMES:
        need = [f"{leg}_{n}" for n in ("thigh", "shin", "crank", "coupler", "bellcrank", "conrod", "foot")]
        missing = [n for n in need if n not in org]
        if missing:
            raise ValueError(f"CAD URDF is missing links {missing} "
                             "(foot links: python3 -I tools/cad/add_feet.py urdf/quadruped_cad.urdf)")
        hip3 = org[f"{leg}_thigh"]
        bell3 = org[f"{leg}_bellcrank"]
        if abs(hip3[0] - bell3[0]) > 1e-4 or abs(hip3[2] - bell3[2]) > 1e-4:
            raise ValueError(f"{leg}: bellcrank pivot is not on the hip axis -- different linkage, "
                             "linkage.py needs updating")
        for key in (f"{leg}_loop_coupler_bellcrank", f"{leg}_loop_conrod_shin"):
            if key not in loops:
                raise ValueError(f"CAD URDF has no '<!-- LOOP {key} ... -->' comment")
            a, b = loops[key]
            if np.hypot(*(a - b)[[0, 2]]) > 1e-4:
                raise ValueError(f"{key}: the loop does not close in the CAD pose ({a} vs {b})")

        def p2(v):
            return np.array([v[0] - hip3[0], v[2] - hip3[2]])

        pts = {
            "K": p2(org[f"{leg}_shin"]),
            "D": p2(org[f"{leg}_crank"]),
            "P": p2(org[f"{leg}_coupler"]),
            "Q": p2(loops[f"{leg}_loop_coupler_bellcrank"][1]),
            "C": p2(org[f"{leg}_conrod"]),
            "S": p2(loops[f"{leg}_loop_conrod_shin"][1]),
            "F": p2(org[f"{leg}_foot"]),
        }
        foot_r = 0.011
        for link in root.findall("link"):
            if link.get("name") == f"{leg}_foot":
                sph = link.find("collision/geometry/sphere")
                if sph is not None:
                    foot_r = float(sph.get("radius"))
        link_y = {n: float(org[f"{leg}_{n}"][1]) for n in
                  ("thigh", "shin", "crank", "coupler", "bellcrank", "conrod")}
        legs[leg] = LegGeometry(leg, hip3.copy(), float(org[f"{leg}_foot"][1]), foot_r, pts, link_y)
    return legs


# --------------------------------------------------------------------------- the linkage
class KneeLinkage:
    """(thigh, knee) <-> (thigh, crank) for one leg. Angles in radians, conventions in the module doc."""

    def __init__(self, geo: LegGeometry):
        self.geo = geo
        p = geo.pts
        K, D, P, Q, C, S, F = (p[k] for k in "KDPQCSF")
        O = np.zeros(2)
        self.L1, self.L2 = geo.L1, geo.L2
        self.D = D
        self.rc = float(np.linalg.norm(P - D))         # crank radius
        self.lc = float(np.linalg.norm(Q - P))         # coupler length
        self.rb1 = float(np.linalg.norm(Q))            # bellcrank arm to the coupler
        self.rb2 = float(np.linalg.norm(C))            # bellcrank arm to the conrod
        self.bell = _ang(Q) - _ang(C)                  # fixed angle between the two bellcrank arms
        self.lr = float(np.linalg.norm(S - C))         # conrod length
        self.ls = float(np.linalg.norm(S - K))         # knee -> conrod pin on the shin
        self.shin_s = _ang(S - K) - _ang(F - K)        # fixed angle on the shin between pin and foot
        # assembly branch of each circle intersection, taken from the CAD pose
        self.side_C = _side(O, S, C)                   # C from (hip, S)
        self.side_P = _side(D, Q, P)                   # P from (drive axis, Q)
        self.side_Q = _side(P, O, Q)                   # Q from (P, hip)
        self.side_S = _side(C, K, S)                   # S from (C, knee)
        # CAD pose angles (for the centre-of-mass maths)
        self.cad = self.points(geo.cad_thigh, geo.cad_shin - geo.cad_thigh)
        if self.cad is None or np.linalg.norm(self.cad["P"] - P) > 1e-6:
            raise ValueError(f"{geo.name}: linkage does not reproduce its own CAD pose")
        self.crank_ref = self.crank_from_joint(REF_THIGH, REF_KNEE)
        if self.crank_ref is None:
            raise ValueError(f"{geo.name}: the reference (standing) pose is not reachable")

    # ---------------------------------------------------------------- joint -> servo
    def points(self, phi_t, k):
        """All linkage points for thigh phi_t and knee k (from the leg side: shin given -> crank).
        Returns dict of 2-D points (rel. hip) incl. 'c' = crank polar angle, or None if it can't close."""
        t = down_angle_to_polar(phi_t)
        s = down_angle_to_polar(phi_t + k)
        K = _pol(t, self.L1)
        F = K + _pol(s, self.L2)
        S = K + _pol(s + self.shin_s, self.ls)
        # Of the two ways each loop could close, keep the one the CRANK-DRIVEN mechanism is in
        # (same side as in the CAD pose for the triangles the forward map uses). Picking by the
        # inverse triangles instead would silently jump to the other assembly near a dead point.
        C = self._pick(np.zeros(2), self.rb2, S, self.lr,
                       lambda c: _side(c, K, S) == self.side_S, self.side_C)
        if C is None:
            return None
        Q = _pol(_ang(C) + self.bell, self.rb1)
        P = self._pick(self.D, self.rc, Q, self.lc,
                       lambda p: _side(p, np.zeros(2), Q) == self.side_Q, self.side_P)
        if P is None:
            return None
        return {"K": K, "F": F, "S": S, "C": C, "Q": Q, "P": P, "D": self.D, "c": _ang(P - self.D)}

    @staticmethod
    def _pick(c0, r0, c1, r1, wanted, default_side):
        cands = [x for x in (_circles(c0, r0, c1, r1, sd) for sd in (default_side, -default_side))
                 if x is not None and wanted(x)]
        return cands[0] if cands else None

    def crank_from_joint(self, phi_t, k):
        pts = self.points(phi_t, k)
        return None if pts is None else pts["c"]

    # ---------------------------------------------------------------- servo -> joint
    def knee_from_crank(self, phi_t, c):
        """Knee bend k for thigh phi_t and crank polar angle c. None if the linkage can't close."""
        P = self.D + _pol(c, self.rc)
        Q = _circles(P, self.lc, np.zeros(2), self.rb1, self.side_Q)
        if Q is None:
            return None
        C = _pol(_ang(Q) - self.bell, self.rb2)
        K = _pol(down_angle_to_polar(phi_t), self.L1)
        S = _circles(C, self.lr, K, self.ls, self.side_S)
        if S is None:
            return None
        s = _ang(S - K) - self.shin_s
        return _wrap(polar_to_down_angle(s) - phi_t)

    # ---------------------------------------------------------------- quality / derivatives
    def transmission(self, phi_t, k):
        """The two 'transmission angles' (rad, 0..pi): coupler-vs-bellcrank and conrod-vs-shin.
        Near 0 or pi a loop is straight -> it locks up and needs infinite servo torque."""
        p = self.points(phi_t, k)
        if p is None:
            return None

        def between(u, v):
            cosv = float(np.dot(u, v) / (np.linalg.norm(u) * np.linalg.norm(v)))
            return math.acos(max(-1.0, min(1.0, cosv)))

        return (between(p["P"] - p["Q"], -p["Q"]), between(p["C"] - p["S"], p["K"] - p["S"]))

    def healthy(self, phi_t, k):
        """True if the pose is inside the knee limits and both loops are far from locking up."""
        if not (KNEE_MIN - 1e-9 <= k <= KNEE_MAX + 1e-9):
            return False
        tr = self.transmission(phi_t, k)
        return tr is not None and all(MIN_TRANSMISSION <= a <= math.pi - MIN_TRANSMISSION for a in tr)

    def crank_partials(self, phi_t, k, h=1e-6):
        """(dc/dphi_t, dc/dk): how fast the crank must turn per radian of thigh / knee."""
        c0 = self.crank_from_joint(phi_t, k)
        ct = self.crank_from_joint(phi_t + h, k)
        ck = self.crank_from_joint(phi_t, k + h)
        if None in (c0, ct, ck):
            return None
        return _wrap(ct - c0) / h, _wrap(ck - c0) / h

    def servo_torques(self, phi_t, k, tau_thigh, tau_knee):
        """Joint torques (thigh about the hip axis with the knee FIXED, knee) -> servo torques
        (hip servo, drive servo). Virtual work: tau_h*dphi + tau_d*dc = tau_t*dphi + tau_k*dk."""
        d = self.crank_partials(phi_t, k)
        if d is None:
            return None
        ct, ck = d
        tau_drive = tau_knee / ck
        tau_hip = tau_thigh - tau_drive * ct
        return tau_hip, tau_drive

    # ---------------------------------------------------------------- for the centre of mass
    def link_rotations(self, phi_t, k):
        """Rotation (rad, in the x-z plane, counter-clockwise = same sense as phi) of every link
        relative to the CAD pose, plus its frame origin (2-D, rel. hip). None if unreachable."""
        p = self.points(phi_t, k)
        if p is None:
            return None
        c = self.cad
        return {
            "thigh": (_ang(p["K"]) - _ang(c["K"]), np.zeros(2)),
            "shin": (_ang(p["F"] - p["K"]) - _ang(c["F"] - c["K"]), p["K"]),
            "crank": (_ang(p["P"] - p["D"]) - _ang(c["P"] - c["D"]), p["D"]),
            "coupler": (_ang(p["Q"] - p["P"]) - _ang(c["Q"] - c["P"]), p["P"]),
            "bellcrank": (_ang(p["Q"]) - _ang(c["Q"]), np.zeros(2)),
            "conrod": (_ang(p["S"] - p["C"]) - _ang(c["S"] - c["C"]), p["C"]),
        }


def rotate_xz(v, a):
    """Rotate a 2-D (x, z) vector counter-clockwise by a."""
    return _rot(v, a)
