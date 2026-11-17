"""
monitor_table.py -- the text table used by `servo_monitor`. No ROS imports (unit-tested in
test/test_debug_tools.py).

Real robot (hardware_bridge running): one row per joint/servo pair
    joint     servo     gpio  ctrl deg  servo deg   us   est deg  flags
    fl_knee   fl_drive    14   +12.0     +16.8    1624   +12.0   SLEW
  ctrl  = what quad_controller asks (joint angle)
  servo = the servo angle actually sent (for the knee this is the DRIVE crank angle, not the knee!)
  us    = the pulse width on the wire
  est   = the joint angle that pulse should produce. NOT MEASURED -- the servos report nothing.
Sim (no bridge): ctrl = /joint_command, est = /joint_states from Isaac (real measurement there).
"""
import math

ORDER = ["fl_hip", "fl_knee", "fr_hip", "fr_knee", "rl_hip", "rl_knee", "rr_hip", "rr_knee"]


def servo_of(joint):
    return joint.replace("_knee", "_drive")


def _status_dict(msg):
    """DiagnosticArray -> {name: {key: value, '_msg': message, '_hw': hardware_id, '_level': level}}"""
    out = {}
    for st in msg.status:
        d = {kv.key: kv.value for kv in st.values}
        d["_msg"], d["_hw"], d["_level"] = st.message, st.hardware_id, st.level
        out[st.name] = d
    return out


def _num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def _f(v, width, fmt="{:+.1f}"):
    v = _num(v)
    return ("-" if v is None else fmt.format(v)).rjust(width)


def build_table(ctrl, cmd, meas, header_lines=(), err_warn=5.0):
    """ctrl: /joint_command {joint: rad}; cmd: _status_dict(/debug/servo_command) (empty in sim);
    meas: /joint_states {joint: rad}. Returns the table as text."""
    rows = list(header_lines)
    head = f"{'joint':8s} {'servo':9s} {'gpio':>4s} {'ctrl°':>7s} {'servo°':>7s} {'us':>5s} {'est°':>7s}"
    if not cmd:
        head += f" {'err°':>6s}"
    head += "  flags"
    rows += [head, "-" * len(head)]
    for j in ORDER:
        c = cmd.get(servo_of(j), {})
        gpio = (c.get("_hw") or "").replace("GPIO ", "")
        ctrl_deg = _num(c.get("controller_target_deg"))
        if ctrl_deg is None and j in ctrl:
            ctrl_deg = math.degrees(ctrl[j])
        est = _num(c.get("estimated_joint_deg"))
        if est is None and j in meas:
            est = math.degrees(meas[j])
        flags = []
        if c.get("clamped_by_limit") == "True":
            flags.append("LIM")
        if c.get("slew_limited") == "True":
            flags.append("SLEW")
        if c.get("_msg", "").startswith("NOT SENDING"):
            flags.append("OFF")
        line = (f"{j:8s} {servo_of(j):9s} {gpio:>4s} {_f(ctrl_deg, 7)} {_f(c.get('servo_sent_deg'), 7)}"
                f" {_f(c.get('pulse_us'), 5, '{:.0f}')} {_f(est, 7)}")
        if not cmd:                                       # sim: Isaac measures, so an error means something
            err = None if ctrl_deg is None or est is None else ctrl_deg - est
            line += f" {_f(err, 6)}"
            if err is not None and abs(err) > err_warn:
                flags.append("ERR")
        rows.append(line + "  " + " ".join(flags))
    return "\n".join(rows)
