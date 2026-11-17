"""PWM hardware side without hardware: protocol bytes, servo map, yaml editing, bridge maths."""
import math
import os
import shutil
import struct
import sys

import numpy as np
import pytest

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, ".."))

from QuadPkg.hardware import protocol as P  # noqa: E402
from QuadPkg.hardware.servo_map import (JOINT_ORDER, SERVO_ORDER, ServoMap, joints_to_servos,  # noqa: E402
                                        load_hardware_yaml, servos_to_joints, write_yaml_value)
from QuadPkg.kinematics.leg_kinematics import QuadKinematics  # noqa: E402

ROOT = os.path.join(HERE, "..")
HW = os.path.join(ROOT, "config", "hardware.yaml")
FW = os.path.join(ROOT, "firmware", "esp32_pwm_bridge", "pwm_bridge.cpp")


@pytest.fixture(scope="module")
def kin():
    return QuadKinematics(os.path.join(ROOT, "urdf", "quadruped_cad.urdf"))


def test_frame_round_trip():
    frames = P.FrameParser().feed(b"\x00\x13" + P.build_targets([1500, 1499.6, 2500]) + P.encode(P.HELLO))
    assert [f[0] for f in frames] == [P.TARGETS, P.HELLO]
    assert frames[0][1] == bytes([3]) + struct.pack("<3H", 1500, 1500, 2500)


def test_bad_crc_is_rejected():
    f = bytearray(P.build_output(0xFF, True))
    f[-1] ^= 0xFF
    pr = P.FrameParser()
    assert pr.feed(bytes(f)) == [] and pr.bad_crc == 1


def test_config_layout_matches_firmware():
    """firmware: len == 1 + n + 10, fields pwm_hz u16, state_hz u8, watchdog u16, act u8, min u16, max u16"""
    f = P.build_config([13, 14, 27, 26, 25, 33, 32, 23], 50, 20, 500, True, 600, 2400)
    (ftype, payload), = P.FrameParser().feed(f)
    n = payload[0]
    assert ftype == P.CONFIG and len(payload) == 1 + n + 10
    assert struct.unpack_from("<HBHBHH", payload, 1 + n) == (50, 20, 500, 1, 600, 2400)


def test_firmware_and_python_agree_on_constants():
    src = open(FW, encoding="utf-8").read()
    for name, val in (("PROTO_VERSION", P.PROTO_VERSION), ("H_HELLO", P.HELLO), ("H_CONFIG", P.CONFIG),
                      ("H_TARGETS", P.TARGETS), ("H_OUTPUT", P.OUTPUT), ("E_STATE", P.E_STATE),
                      ("E_OUTPUT", P.E_OUTPUT), ("E_CONFIG", P.E_CONFIG), ("E_HELLO", P.E_HELLO)):
        line = next(ln for ln in src.splitlines() if ln.startswith(f"#define {name} "))
        assert int(line.split()[2], 0) == val, name


def test_decode_state():
    payload = struct.pack("<IBHBH", 99, 8, 0b00000101, 0b110, 11800) + struct.pack("<8H", *range(1500, 1508))
    st = P.decode_state(payload)
    assert st.outputs[:3] == [True, False, True] and not st.watchdog and st.targets_valid
    assert st.vbat == pytest.approx(11.8) and st.pulses[7] == 1507


def test_servo_map_reference_is_center_plus_offset():
    m = ServoMap([1, 2, 3, 4, 5, 13, 14, 15], [1.0, -1.0] * 4, [10, -20, 0, 0, 0, 0, 0, 5])
    assert np.allclose(m.angle_to_pulse(np.zeros(8)), 1500 + np.array([10, -20, 0, 0, 0, 0, 0, 5]))
    p = m.angle_to_pulse(np.radians([10] * 8))
    assert p[0] == pytest.approx(1510 + 74.07, abs=0.01) and p[1] == pytest.approx(1480 - 74.07, abs=0.01)
    s = np.radians([5, -7, 20, 0, 1, 2, 3, 4])
    assert np.allclose(m.pulse_to_angle(m.angle_to_pulse(s)), s)


def test_servo_map_rejects_bad_config():
    with pytest.raises(ValueError):
        ServoMap([1, 1, 3, 4, 5, 6, 7, 8], [1.0] * 8, [0] * 8)          # duplicate pin
    with pytest.raises(ValueError):
        ServoMap([1, 2, 3, 4, 5, 6, 7, 8], [1.0] * 8, [0] * 8, us_per_deg=0.5)


def test_joint_servo_round_trip(kin):
    q = np.radians([5, -10, -3, 12, 8, 0, -6, -15])
    s, bad = joints_to_servos(kin, q)
    assert not bad
    assert np.allclose(servos_to_joints(kin, s), q, atol=1e-9)


def test_unhealthy_leg_is_refused(kin):
    q = np.zeros(8)
    q[1] = math.radians(-60)          # fl knee at 36 deg: the linkage would lock up
    _, bad = joints_to_servos(kin, q)
    assert bad == ["fl"]


def test_yaml_editing_keeps_comments(tmp_path):
    f = tmp_path / "hw.yaml"
    shutil.copy(HW, f)
    write_yaml_value(str(f), "offset_us", [1, -2, 3, -4, 5, -6, 7, -8])
    write_yaml_value(str(f), "direction", [1.0, -1.0, 1.0, -1.0, 1.0, 1.0, -1.0, 1.0])
    write_yaml_value(str(f), "calibrated", True)
    p = load_hardware_yaml(str(f))
    assert p["offset_us"] == [1, -2, 3, -4, 5, -6, 7, -8] and p["calibrated"] is True
    assert all(isinstance(d, float) for d in p["direction"])
    assert "Servo order of EVERY list below" in f.read_text()


def test_default_yaml_is_consistent():
    p = load_hardware_yaml(HW)
    m = ServoMap.from_params(p)
    assert len(m.pins) == 8 and p["calibrated"] is False
    assert SERVO_ORDER[1] == "fl_drive" and JOINT_ORDER[1] == "fl_knee"
