"""
Kinematics, knee linkage and gait. No ROS needed:
    cd src/QuadPkg && python3 -m pytest test/ -v
"""
import math
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, HERE)

from QuadPkg.description.robot_description import load_robot_xml  # noqa: E402
from QuadPkg.gait.controller import GaitController, GaitParams  # noqa: E402
from QuadPkg.kinematics.leg_kinematics import QuadKinematics  # noqa: E402
from QuadPkg.kinematics.linkage import (KNEE_MAX, KNEE_MIN, LEG_NAMES, REF_KNEE, REF_THIGH,  # noqa: E402
                                        KneeLinkage, read_legs)
from urdf_fk import Urdf  # noqa: E402

ROOT = os.path.join(HERE, "..")
CAD = os.path.join(ROOT, "urdf", "quadruped_cad.urdf")
SIM = os.path.join(ROOT, "urdf", "quadruped_sim.urdf")
PAYLOAD = os.path.join(ROOT, "config", "payload.yaml")


@pytest.fixture(scope="module")
def kin():
    return QuadKinematics(CAD)


@pytest.fixture(scope="module")
def kin_payload():
    return QuadKinematics(load_robot_xml(CAD, PAYLOAD))


# ------------------------------------------------------------------ linkage
def test_cad_geometry():
    """thigh = shin = 150 mm, every leg the same linkage, loops close."""
    legs = read_legs(CAD)
    for g in legs.values():
        assert abs(g.L1 - 0.150) < 1e-3 and abs(g.L2 - 0.150) < 1e-3
        assert abs(g.foot_radius - 0.011) < 5e-4


def test_linkage_predicts_the_other_legs_cad_pose():
    """FL's linkage, fed FR/RR's CAD (thigh, knee), must give FR/RR's CAD crank angle.
    The STEP has two different leg poses, so this checks the linkage model against real CAD data."""
    legs = read_legs(CAD)
    fl = KneeLinkage(legs["fl"])
    for name in ("fr", "rr"):
        g = legs[name]
        c = fl.crank_from_joint(g.cad_thigh, g.cad_shin - g.cad_thigh)
        p = g.pts
        actual = math.atan2(*(p["P"] - p["D"])[::-1])
        assert abs(math.degrees(c - actual)) < 0.1, name


def test_linkage_round_trip_everywhere_it_is_healthy(kin):
    for leg in kin.legs.values():
        L = leg.linkage
        for t in np.radians(np.arange(-95, 1, 5)):
            for k in np.radians(np.arange(45, 136, 1)):
                if not L.healthy(t, k):
                    continue
                c = L.crank_from_joint(t, k)
                assert c is not None
                assert abs(L.knee_from_crank(t, c) - k) < 1e-9


def test_reference_pose_is_zero_everywhere(kin):
    for leg in kin.legs.values():
        assert np.allclose(leg.servo_angles([0.0, 0.0]), 0.0, atol=1e-12)
        foot = leg.fk([0.0, 0.0])
        assert abs(foot[0] - leg.hip[0]) < 1e-4                    # foot under the hip axis (CAD: 0.01 mm)
        assert abs(leg.hip[2] - foot[2] - 0.30 * math.cos(math.radians(48))) < 1e-3
        q, ok = leg.ik(foot)
        assert ok and np.allclose(q, 0.0, atol=1e-9)
        assert leg.healthy([0.0, 0.0])


def test_knee_limits_avoid_lockup(kin):
    L = kin.legs["fl"].linkage
    assert L.healthy(REF_THIGH, REF_KNEE)
    assert not L.healthy(REF_THIGH, KNEE_MIN - 0.05)
    assert not L.healthy(REF_THIGH, KNEE_MAX + 0.05)


def test_drive_servo_turns_with_knee_and_hip(kin):
    """+knee -> +drive; with the drive servo fixed, moving the hip changes the knee (coupled)."""
    leg = kin.legs["fl"]
    s0 = leg.servo_angles([0.0, 0.0])
    s1 = leg.servo_angles([0.0, 0.1])
    assert s1[1] > s0[1] + 0.1                 # crank turns MORE than the knee (gain ~1.4)
    q = leg.joint_from_servo(np.array([0.1, 0.0]))
    assert abs(q[1]) > 0.05                     # knee moved although only the hip servo moved


def test_torque_through_linkage_is_consistent(kin):
    """Virtual work: servo power == joint power for any small motion."""
    L = kin.legs["fl"].linkage
    t, k, tt, tk = REF_THIGH, REF_KNEE, 1.3, -2.1
    th, td = L.servo_torques(t, k, tt, tk)
    ct, ck = L.crank_partials(t, k)
    for dt, dk in ((1e-4, 0), (0, 1e-4), (3e-5, -2e-5)):
        assert abs((th * dt + td * (ct * dt + ck * dk)) - (tt * dt + tk * dk)) < 1e-9


# ------------------------------------------------------------------ IK / FK / sim model
def test_ik_round_trip_over_walking_workspace(kin):
    rng = np.random.default_rng(0)
    for leg in kin.legs.values():
        for _ in range(500):
            p = leg.neutral_foot + [rng.uniform(-0.04, 0.04), 0.0, rng.uniform(-0.04, 0.05)]
            q, ok = leg.ik(p)
            assert ok, (leg.name, p)
            assert np.linalg.norm(leg.fk(q) - p) < 1e-9


def test_sim_urdf_matches_the_model(kin):
    """The generated serial URDF puts every foot where the linkage model does, same COM."""
    sim = Urdf(SIM)
    rng = np.random.default_rng(1)
    for _ in range(100):
        q = {j: rng.uniform(-0.4, 0.4) for j in kin.joint_names}
        for name, leg in kin.legs.items():
            _, p = sim.pose(f"{name}_foot", q)
            assert np.linalg.norm(p - leg.fk([q[f"{name}_hip"], q[f"{name}_knee"]])) < 1e-6
    c_sim, m_sim = sim.com({})
    c, m = kin.center_of_mass({})
    assert abs(m_sim - m) < 0.01 and np.linalg.norm(c_sim - c) < 3e-4


def test_sim_urdf_is_up_to_date():
    from QuadPkg.description.sim_urdf import build
    with open(SIM, encoding="utf-8") as f:
        assert f.read() == build(CAD), "regenerate: python3 -m QuadPkg.description.sim_urdf"


def test_payload_adds_mass(kin, kin_payload):
    assert 1.9 < kin_payload.total_mass - kin.total_mass < 2.1


# ------------------------------------------------------------------ gait
def test_gait_is_smooth_reachable_and_healthy(kin_payload):
    """Whole scenario: no joint jumps > 0.1 rad per 20 ms tick, no unreachable / lock-up poses."""
    ctrl = GaitController(kin_payload, GaitParams(gait_period=1.0, duty_factor=0.65, step_height=0.025,
                                                  max_step_length=0.06, max_vx=0.08, max_wz=0.25,
                                                  height_transition_time=2.5))
    script = [(3.5, "sit", (0, 0, 0)), (3, "stand", (0, 0, 0)), (4, "stand", (0.08, 0, 0)),
              (3, "stand", (0, 0, 0.25)), (3, "stand", (0, 0.1, 0)), (3, "stand", (0, 0, 0)),
              (3, "sit", (0, 0, 0))]
    prev, dt, states = None, 0.02, []
    for dur, mode, cmd in script:
        ctrl.set_mode(mode)
        ctrl.set_command(*cmd)
        for _ in range(int(dur / dt)):
            angles = ctrl.update(dt)
            for name, leg in kin_payload.legs.items():
                assert leg.healthy([angles[j] for j in leg.joint_names]), (name, angles)
            if prev is not None:
                assert max(abs(angles[j] - prev[j]) for j in angles) < 0.1
            prev = angles
        states.append(ctrl.state)
    assert ctrl.unreachable_count == 0
    # the sideways command (0, 0.1, 0) is ignored -> STAND
    assert states == ["SIT", "STAND", "WALK", "WALK", "STAND", "STAND", "SIT"]


def test_turning_uses_different_left_right_steps(kin):
    ctrl = GaitController(kin, GaitParams())
    ctrl.vel = np.array([0.0, 0.0, 0.25])
    off = ctrl._trot_offsets(0.0)
    assert off["fl"][0] * off["rr"][0] < 0      # same phase, left vs right side: opposite steps
    assert all(abs(o[1]) < 1e-12 for o in off.values())   # never sideways


def test_feet_centred_under_com(kin_payload):
    ctrl = GaitController(kin_payload, GaitParams())
    com, _ = kin_payload.center_of_mass(ctrl.stand_angles)
    feet = np.mean([leg.fk([ctrl.stand_angles[j] for j in leg.joint_names])
                    for leg in kin_payload.legs.values()], axis=0)
    assert abs(com[0] - feet[0]) < 1e-3


def test_leg_names():
    assert LEG_NAMES == ("fl", "fr", "rl", "rr")
