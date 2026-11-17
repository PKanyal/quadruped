"""Debug helpers (no ROS):  python3 -m pytest test/test_debug_tools.py -v"""
import os
import sys
from types import SimpleNamespace as NS

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from QuadPkg.debug import check_robot  # noqa: E402
from QuadPkg.debug.monitor_table import ORDER, _status_dict, build_table  # noqa: E402

ROOT = os.path.join(os.path.dirname(__file__), "..")
ARGS = ["--urdf", os.path.join(ROOT, "urdf", "quadruped_cad.urdf"),
        "--payload", os.path.join(ROOT, "config", "payload.yaml"),
        "--params", os.path.join(ROOT, "config", "quad_params.yaml"),
        "--hardware", os.path.join(ROOT, "config", "hardware.yaml")]


def _diag(rows):
    return NS(status=[NS(name=n, message=kv.pop("_msg", ""), hardware_id="GPIO 14", level=0,
                         values=[NS(key=k, value=v) for k, v in kv.items()]) for n, kv in rows.items()])


def test_table_real_robot_flags():
    rows = {j.replace("_knee", "_drive"): {"controller_target_deg": "+0.00", "servo_sent_deg": "+0.00",
                                           "pulse_us": "1500", "estimated_joint_deg": "+0.00"} for j in ORDER}
    rows["fl_drive"].update(clamped_by_limit="True", slew_limited="True", servo_sent_deg="+16.80",
                            pulse_us="1624")
    text = build_table({}, _status_dict(_diag(rows)), {})
    line = next(ln for ln in text.splitlines() if ln.startswith("fl_knee"))
    assert "fl_drive" in line and "1624" in line and "LIM" in line and "SLEW" in line
    assert "err" not in text.splitlines()[0]            # no fake error column on the real robot


def test_table_sim_mode_uses_joint_states():
    ctrl = {j: 0.0 for j in ORDER}
    meas = dict(ctrl)
    meas["rr_knee"] = 0.2
    text = build_table(ctrl, {}, meas)
    assert "ERR" in next(ln for ln in text.splitlines() if ln.startswith("rr_knee"))


def test_check_robot_passes_on_default_config(capsys):
    assert check_robot.main(ARGS) == 0
    assert "RESULT: 0 error(s)" in capsys.readouterr().out


def test_check_robot_flags_heavy_offcentre_payload(capsys):
    rc = check_robot.main(ARGS + ["--add", "brick", "6.0", "0.0", "0.12", "0.05"])
    out = capsys.readouterr().out
    assert rc >= 1 and "sideways offset" in out or "left of the feet" in out
