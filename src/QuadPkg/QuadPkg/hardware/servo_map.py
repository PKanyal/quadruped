"""
servo_map.py -- joint angles  <->  servo angles  <->  PWM pulse widths. No ROS (used by the bridge,
servo_tool and the tests).

TWO STEPS
  1. joint -> servo   (kinematics/leg_kinematics.py, through the knee linkage)
        {leg}_hip  (thigh)       ->  {leg}_hip   servo  (same angle, direct drive)
        {leg}_knee (knee bend)   ->  {leg}_drive servo  (crank angle -- depends on knee AND hip)
     Both servo angles are 0 in the standing reference pose, + = leg forward / knee bends more.

  2. servo angle -> pulse
        pulse_us = center_us + offset_us + direction * angle_deg * us_per_deg

        center_us   1500 = the middle of the servo's travel. Horns are mounted with the servo at
                    exactly 1500 us and the leg in the reference pose  (servo_tool center).
        offset_us   per servo trim, because a spline tooth is 7-15 deg: measured with
                    `servo_tool calib`. 1 us ~ 0.13 deg (270 deg servo) / 0.09 deg (180 deg servo).
        direction   +1 / -1: which way a longer pulse turns the joint (`servo_tool jog`).
        us_per_deg  2000 us / 270 deg = 7.41 (270 deg servo),  2000 / 180 = 11.11 (180 deg servo).
                    Check yours with `servo_tool travel` BEFORE mounting the horns.
"""
import math
import re

import numpy as np
import yaml

from QuadPkg.kinematics.linkage import LEG_NAMES

SERVO_ORDER = [f"{leg}_{s}" for leg in LEG_NAMES for s in ("hip", "drive")]
JOINT_ORDER = [f"{leg}_{s}" for leg in LEG_NAMES for s in ("hip", "knee")]
# placeholder wiring -- put YOUR pins in config/hardware.yaml `gpio_pin`
DEFAULT_PINS = [13, 14, 27, 26, 25, 33, 32, 23]

MOTION_HINT = {
    "hip": "whole leg swings FORWARD (thigh turns toward the nose)",
    "drive": "knee bends MORE: foot comes up / closer to the body (hip does not move)",
}


class ServoMap:
    """Servo angle (rad) <-> pulse width (us), for the servos in SERVO_ORDER."""

    def __init__(self, gpio_pin, direction, offset_us, center_us=1500.0, us_per_deg=7.407,
                 pulse_min=500, pulse_max=2500, names=None):
        names = list(names or SERVO_ORDER)
        n = len(names)
        for key, v in (("gpio_pin", gpio_pin), ("direction", direction), ("offset_us", offset_us)):
            if len(v) != n:
                raise ValueError(f"{key} has {len(v)} entries, need {n} (order: {names})")
        if len(set(int(p) for p in gpio_pin)) != n:
            raise ValueError(f"gpio_pin has duplicates: {list(gpio_pin)}")
        for d in direction:
            if d not in (1, -1, 1.0, -1.0):
                raise ValueError(f"direction must be +1 or -1, got {d}")
        if not 2.0 <= us_per_deg <= 20.0:
            raise ValueError(f"us_per_deg {us_per_deg} looks wrong (270 deg servo: 7.41, 180 deg: 11.11)")
        self.names = names
        self.pins = [int(p) for p in gpio_pin]
        self.direction = np.array(direction, dtype=float)
        self.offset = np.array(offset_us, dtype=float)
        self.center = float(center_us)
        self.us_per_rad = float(us_per_deg) * 180.0 / math.pi
        self.pulse_min, self.pulse_max = int(pulse_min), int(pulse_max)

    @property
    def zero_pulses(self):
        """Pulses of the reference pose (all servo angles 0) = centre + trim."""
        return self.center + self.offset

    def angle_to_pulse(self, s):
        p = self.zero_pulses + self.direction * self.us_per_rad * np.asarray(s, dtype=float)
        return np.clip(p, self.pulse_min, self.pulse_max)

    def pulse_to_angle(self, pulses):
        return (np.asarray(pulses, dtype=float) - self.zero_pulses) / (self.direction * self.us_per_rad)

    def angle_limits(self):
        """Servo angle range (rad) that fits inside [pulse_min, pulse_max], per servo."""
        a = (self.pulse_min - self.zero_pulses) / (self.direction * self.us_per_rad)
        b = (self.pulse_max - self.zero_pulses) / (self.direction * self.us_per_rad)
        return np.minimum(a, b), np.maximum(a, b)

    def index(self, name):
        return self.names.index(name)

    @classmethod
    def from_params(cls, p):
        return cls(p.get("gpio_pin", DEFAULT_PINS), p.get("direction", [1.0] * 8),
                   p.get("offset_us", [0] * 8), p.get("center_us", 1500.0), p.get("us_per_deg", 7.407),
                   p.get("pulse_min_us", 500), p.get("pulse_max_us", 2500))


# ---------------------------------------------------------------------- joint <-> servo, whole robot
def joints_to_servos(kin, q):
    """q: 8 joint angles in JOINT_ORDER -> (8 servo angles in SERVO_ORDER, list of bad legs).
    A leg that the linkage can't reach keeps NaN in its two entries."""
    s = np.full(8, np.nan)
    bad = []
    for i, leg in enumerate(LEG_NAMES):
        qi = q[2 * i:2 * i + 2]
        out = kin.legs[leg].servo_angles(qi) if kin.legs[leg].healthy(qi) else None
        if out is None:
            bad.append(leg)
        else:
            s[2 * i:2 * i + 2] = out
    return s, bad


def servos_to_joints(kin, s):
    """8 servo angles -> 8 joint angles (NaN for a leg the linkage can't close)."""
    q = np.full(8, np.nan)
    for i, leg in enumerate(LEG_NAMES):
        out = kin.legs[leg].joint_from_servo(s[2 * i:2 * i + 2])
        if out is not None:
            q[2 * i:2 * i + 2] = out
    return q


def start_pose_joints(kin, name_or_deg):
    """'sit' / 'stand' / [hip_deg, knee_deg] -> 8 joint angles (rad, JOINT_ORDER)."""
    if isinstance(name_or_deg, str):
        if name_or_deg == "stand":
            return np.zeros(8)
        if name_or_deg != "sit":
            raise ValueError(f"start_pose must be 'sit', 'stand' or [hip_deg, knee_deg], got {name_or_deg}")
        from QuadPkg.gait.controller import GaitController, GaitParams
        ctrl = GaitController(kin, GaitParams())
        return np.array([ctrl.sit_angles[j] for j in JOINT_ORDER])
    hip, knee = (math.radians(float(v)) for v in name_or_deg)
    return np.array([hip, knee] * 4)


# ---------------------------------------------------------------------- yaml
def load_hardware_yaml(path):
    """config/hardware.yaml -> plain dict of hardware_bridge parameters."""
    with open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f)
    return data["hardware_bridge"]["ros__parameters"]


def write_yaml_value(path, key, value):
    """Replace `key: ...` in hardware.yaml in place, keeping every comment. `value` = list or scalar.
    Lists are written on ONE line ([a, b, ...])."""
    with open(path, encoding="utf-8") as f:
        text = f.read()
    if isinstance(value, (list, tuple, np.ndarray)):
        def fmt(v):
            if isinstance(v, (bool, np.bool_)):
                return "true" if v else "false"
            if isinstance(v, (int, np.integer)):
                return str(int(v))
            return f"{float(v):.1f}"
        new = "[" + ", ".join(fmt(v) for v in value) + "]"
    elif isinstance(value, bool):
        new = "true" if value else "false"
    else:
        new = str(value)
    # key: value  OR  key: [ ... ] possibly spanning several lines, keep a trailing comment
    pat = re.compile(rf"^(\s*{re.escape(key)}:\s*)(\[[^\]]*\]|[^#\n]*?)(\s*(#.*)?)$", re.M)
    if not pat.search(text):
        raise KeyError(f"'{key}:' not found in {path}")
    text = pat.sub(lambda m: m.group(1) + new + m.group(3), text, count=1)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)
