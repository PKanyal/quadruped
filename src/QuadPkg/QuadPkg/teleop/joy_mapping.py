"""Gamepad mapping helpers for joy_teleop (no ROS, unit-tested)."""


def parse_button_map(entries):
    """["0:stand", "2:hello"] -> {0: "stand", 2: "hello"}"""
    out = {}
    for e in entries:
        if not str(e).strip():
            continue
        idx, _, name = str(e).partition(":")
        out[int(idx)] = name.strip()
    return out


def parse_axis_map(entries):
    """["7:+:forward", "7:-:backward"] -> {(7, +1): "forward", (7, -1): "backward"}"""
    out = {}
    for e in entries:
        if not str(e).strip():
            continue
        idx, sign, name = str(e).split(":", 2)
        out[(int(idx), 1 if sign.strip() == "+" else -1)] = name.strip()
    return out


def stick_to_twist(axes, axis_lin, axis_ang, scale_lin, scale_ang, deadzone):
    """Stick values (-1..1) -> (vx, wz) with a deadzone, rescaled so motion starts smoothly at its edge."""
    def shaped(i):
        v = axes[i] if 0 <= i < len(axes) else 0.0
        if abs(v) < deadzone:
            return 0.0
        return (abs(v) - deadzone) / (1.0 - deadzone) * (1 if v > 0 else -1)
    return shaped(axis_lin) * scale_lin, shaped(axis_ang) * scale_ang
