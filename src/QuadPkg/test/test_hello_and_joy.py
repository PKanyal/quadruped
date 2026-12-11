"""Hello gesture + gamepad mapping. No ROS needed:  python3 -m pytest test/test_hello_and_joy.py -v"""
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, ".."))

from QuadPkg.description.robot_description import load_robot_xml  # noqa: E402
from QuadPkg.gait.controller import GaitController, GaitParams  # noqa: E402
from QuadPkg.kinematics.leg_kinematics import QuadKinematics  # noqa: E402
from QuadPkg.teleop.joy_mapping import parse_axis_map, parse_button_map, stick_to_twist  # noqa: E402

ROOT = os.path.join(HERE, "..")
KIN = QuadKinematics(load_robot_xml(os.path.join(ROOT, "urdf", "quadruped_cad.urdf"),
                                    os.path.join(ROOT, "config", "payload.yaml")))


def standing():
    c = GaitController(KIN, GaitParams(stance_x_shift=0.0, start_mode="stand"))
    for _ in range(300):
        c.update(0.02)
    assert c.state == "STAND"
    return c


def _inside(pt, tri):
    m = []
    for i in range(3):
        a, b, c = tri[i], tri[(i + 1) % 3], tri[(i + 2) % 3]
        e = b - a
        n = np.array([-e[1], e[0]]) / np.linalg.norm(e)
        if np.dot(c - a, n) < 0:
            n = -n
        m.append(np.dot(pt - a, n))
    return min(m)


@pytest.mark.parametrize("leg", ["fr", "fl"])
def test_hello_runs_smooth_reachable_and_balanced(leg):
    c = standing()
    stand_z = KIN.foot_positions(c.last_angles)[leg][2]
    c.set_mode("hello_" + leg)
    prev, seen = None, set()
    p = c.p
    for _ in range(int((c._hello_duration + 1.0) / 0.02)):
        a = c.update(0.02)
        seen.add(c.state)
        if prev is not None:
            assert max(abs(a[j] - prev[j]) for j in a) / 0.02 < 1.5      # rad/s, slow and smooth
        prev = a
        up_from = p.hello_shift_time + p.hello_lift_time
        if c.state == "HELLO" and up_from < c._hello_t < c._hello_duration - up_from:     # foot up, waving
            feet = KIN.foot_positions(a)
            com, _ = KIN.center_of_mass(a)
            assert _inside(com[:2], [feet[n][:2] for n in KIN.legs if n != leg]) > 0.01   # >= 1 cm margin
            assert feet[leg][2] > stand_z + 0.02                                            # foot clearly up
    assert seen == {"HELLO", "STAND"} and c.state == "STAND" and c.unreachable_count == 0


def test_hello_stops_early_and_waits_for_standstill():
    c = standing()
    c.set_command(0.05, 0.0, 0.0)
    for _ in range(50):
        c.update(0.02)
    c.set_mode("hello")
    c.update(0.02)
    assert c.state == "WALK"                      # waits until the robot stands still
    c.set_command(0.0, 0.0, 0.0)
    for _ in range(400):
        c.update(0.02)
        if c.state == "HELLO":
            break
    assert c.state == "HELLO"
    for _ in range(250):                          # 5 s: foot is up / waving
        c.update(0.02)
    c.set_mode("sit")
    for _ in range(600):
        c.update(0.02)
    assert c.state == "SIT"


def test_joy_mapping():
    assert parse_button_map(["0:stand", "3:hello_fr"]) == {0: "stand", 3: "hello_fr"}
    assert parse_axis_map(["7:+:faster", "7:-:slower"]) == {(7, 1): "faster", (7, -1): "slower"}
    vx, wz = stick_to_twist([0.0, 1.0], 1, 0, 0.055, 0.25, 0.15)
    assert vx == pytest.approx(0.055) and wz == 0.0
    assert stick_to_twist([0.1, 0.1], 1, 0, 0.055, 0.25, 0.15) == (0.0, 0.0)
