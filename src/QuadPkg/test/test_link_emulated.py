"""Esp32Link + servo_tool against an emulated ESP32 on a pseudo-terminal (Linux, needs pyserial)."""
import os
import sys
import time

import numpy as np
import pytest

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
pytest.importorskip("serial")

from fake_esp32 import FakeEsp32  # noqa: E402
from QuadPkg.hardware.esp32_link import Esp32Link  # noqa: E402

PINS = [13, 14, 27, 26, 25, 33, 32, 23]


@pytest.fixture
def esp():
    e = FakeEsp32()
    yield e
    e.close()


def test_hello_config_targets_outputs(esp):
    link = Esp32Link(esp.port, 921600, log=lambda m: None)
    try:
        assert link.hello(timeout=2.0)[0] == 2
        assert link.configure(PINS) == (True, [])
        assert link.outputs(True) == (False, 0)            # refused: no TARGETS yet
        link.set_pulses([1500 + i for i in range(8)])
        time.sleep(0.05)
        ok, mask = link.outputs(True)
        assert ok and mask == 0xFF
        st = link.wait_state(timeout=1.0)
        assert st.pulses == [1500 + i for i in range(8)] and all(st.outputs)
        link.set_pulses([100] * 8)                           # clamped to pulse_min by the "firmware"
        time.sleep(0.1)
        assert link.wait_state(timeout=1.0).pulses == [500] * 8
    finally:
        link.close()


def test_bad_pins_refused(esp):
    link = Esp32Link(esp.port, 921600, log=lambda m: None)
    try:
        link.hello(timeout=2.0)
        ok, bad = link.configure([13, 14, 7, 26, 25, 35, 32, 13])
        assert not ok and bad == [2, 5, 7]                  # flash pin, input-only pin, duplicate
    finally:
        link.close()


def test_servo_tool_glides_to_reference(esp, tmp_path):
    from QuadPkg.hardware import servo_tool
    import shutil
    cfg = tmp_path / "hardware.yaml"
    shutil.copy(os.path.join(HERE, "..", "config", "hardware.yaml"), cfg)
    servo_tool.write_yaml_value(str(cfg), "offset_us", [10, -10, 0, 0, 0, 0, 0, 30])
    tool = servo_tool.Tool(str(cfg), port=esp.port)
    try:
        tool.go(tool.ref_pulses())                           # first move: jump
        assert esp.out == [True] * 8 and esp.pulses[0] == 1510 and esp.pulses[7] == 1530
        tool.go(tool.map.angle_to_pulse(np.radians([5, 0, 0, 0, 0, 0, 0, 0])))   # glide
        assert abs(esp.pulses[0] - (1510 + 5 * tool.map.us_per_rad * np.pi / 180)) <= 1
        tool.limp()
        time.sleep(0.05)
        assert esp.out == [False] * 8
    finally:
        tool.link.close()


def test_angle_then_setzero_saves_that_pose(esp, tmp_path):
    """center -> nudge with `angle` -> setzero: the held pulses become offset_us, calibrated: true."""
    from QuadPkg.hardware import servo_tool
    from QuadPkg.hardware.servo_map import load_hardware_yaml
    import shutil
    cfg = tmp_path / "hardware.yaml"
    shutil.copy(os.path.join(HERE, "..", "config", "hardware.yaml"), cfg)
    tool = servo_tool.Tool(str(cfg), port=esp.port)
    tool.hold = lambda *a, **k: None                       # don't block
    try:
        tool.go(np.full(8, tool.map.center))               # = servo_tool center
        tool.angle("fr_drive", 3.0)                        # +3 deg -> 1500 + 33 us
        tool.setzero(str(cfg))
        p = load_hardware_yaml(str(cfg))
        assert p["calibrated"] is True
        assert p["offset_us"] == [0, 0, 0, round(3 * 11.111), 0, 0, 0, 0]
        assert esp.pulses[3] == 1500 + round(3 * 11.111)
    finally:
        tool.link.close()


def test_teach_absolute_angles_then_save(esp, tmp_path, monkeypatch, capsys):
    """teach: `all 90`, `fr_drive 100`, `2 80`, save -> offsets = the angles relative to 90 deg."""
    from QuadPkg.hardware import servo_tool
    from QuadPkg.hardware.servo_map import load_hardware_yaml
    import builtins
    import shutil
    cfg = tmp_path / "hardware.yaml"
    shutil.copy(os.path.join(HERE, "..", "config", "hardware.yaml"), cfg)
    answers = iter(["all 90", "fr_drive 100", "2 80", "34 10", "rl_hip 999", "show", "save", "y", "quit"])
    monkeypatch.setattr(builtins, "input", lambda *a: next(answers))
    tool = servo_tool.Tool(str(cfg), port=esp.port)
    try:
        tool.teach(str(cfg))
        us = 11.111
        assert esp.pulses[3] == 1500 + round(10 * us) and esp.pulses[1] == 1500 - round(10 * us)
        p = load_hardware_yaml(str(cfg))
        assert p["calibrated"] is True
        assert p["offset_us"] == [0, -round(10 * us), 0, round(10 * us), 0, 0, 0, 0]
        out = capsys.readouterr().out
        assert "outside the servo's range" in out and "? type `help`" in out
    finally:
        tool.link.close()
