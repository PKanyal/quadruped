"""
check_robot.py -- `ros2 run QuadPkg check_robot [options]`   (no ROS needed, robot can be off)

Checks the robot MODEL (URDF + config/payload.yaml + config/quad_params.yaml) and prints
warnings BEFORE you power anything. Run it every time you add/remove weight or change the URDF.

  1. Model         -- CAD URDF has the 4 legs, feet and closed knee loops; masses / inertias valid
  2. Mass table    -- body, each leg, every payload item, total
  3. Centre of mass-- where it is vs. the middle of the 4 feet (tipping risk)
  4. Payload       -- items placed outside the body shell
  5. Servo torque  -- holding torque of every HIP and DRIVE servo (through the knee linkage) vs stall
  6. Poses + gait  -- sit/stand reachable, knee linkage away from lock-up, servo range and speed the
                      gait needs vs. what your servos / pulse window (hardware.yaml) can do

Options
  --urdf PATH           CAD URDF          (default: installed urdf/quadruped_cad.urdf)
  --payload PATH        payload yaml      (default: installed config/payload.yaml, "" = bare robot)
  --params PATH         quad_params.yaml  (default: installed config/quad_params.yaml)
  --hardware PATH       hardware.yaml     (default: installed config/hardware.yaml; for us_per_deg)
  --stall NM            servo stall torque at your voltage (default 15.7 = 160 kg-cm; READ YOUR DATASHEET)
  --speed RADS          servo no-load speed (default 5.2 rad/s = 0.20 s/60 deg; datasheet)
  --foot-load F         fraction of total weight on ONE foot in trot (default 0.60, see quad_params)
  --add NAME MASS X Y Z try an extra mass WITHOUT editing payload.yaml, e.g.
                        --add lidar 0.17 0.10 0 0.19      (kg, metres in base_link: x fwd, y left; repeatable)
  --remove NAME         ignore one payload item, e.g. --remove jetson (repeatable)

Exit code 0 = no problems, 1 = warnings, 2 = errors (handy in scripts).
"""
import argparse
import math
import os
import sys

import numpy as np
import yaml

from QuadPkg.description import robot_description as RD
from QuadPkg.gait.controller import GaitController, GaitParams
from QuadPkg.kinematics.leg_kinematics import QuadKinematics
from QuadPkg.kinematics.linkage import KNEE_MAX, KNEE_MIN, LEG_NAMES, read_legs

G = 9.81
BODY_SHELL = {"x": (-0.338, 0.338), "y": (-0.144, 0.144), "z": (-0.005, 0.165)}   # base_link, metres


def _defaults():
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory("QuadPkg")
    except Exception:                                   # running from the source tree
        share = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", ".."))
    return (os.path.join(share, "urdf", "quadruped_cad.urdf"),
            os.path.join(share, "config", "payload.yaml"),
            os.path.join(share, "config", "quad_params.yaml"),
            os.path.join(share, "config", "hardware.yaml"))


class Report:
    def __init__(self):
        self.n_warn = self.n_err = 0

    def section(self, title):
        print(f"\n=== {title} " + "=" * max(3, 66 - len(title)))

    def ok(self, msg):
        print(f"  [ OK ] {msg}")

    def info(self, msg):
        print(f"         {msg}")

    def warn(self, msg, fix=None):
        self.n_warn += 1
        print(f"  [WARN] {msg}")
        if fix:
            print(f"         -> {fix}")

    def err(self, msg, fix=None):
        self.n_err += 1
        print(f"  [FAIL] {msg}")
        if fix:
            print(f"         -> {fix}")


def load_params(path):
    p = GaitParams()
    if path and os.path.exists(path):
        with open(path, encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        rp = data.get("quad_controller", {}).get("ros__parameters", {})
        for k, v in rp.items():
            if hasattr(p, k) and k != "phase_offsets":
                setattr(p, k, v)
    return p


def payload_items(path, add, remove):
    items = RD.load_payload(path) if path else []
    items = [it for it in items if it["name"] not in set(remove)]
    for name, m, x, y, z in add:
        items.append({"name": name, "mass": float(m), "xyz": [float(x), float(y), float(z)],
                      "size": [0.05, 0.05, 0.05]})
    return items


def build_xml(urdf, items):
    import xml.etree.ElementTree as ET
    root = RD._parse_keep_comments(urdf).getroot()      # keep the <!-- LOOP --> comments
    RD.add_payload(root, items)
    return ET.tostring(root, encoding="unicode")


def check_structure(rep, urdf):
    import xml.etree.ElementTree as ET
    rep.section("1. Model (CAD URDF with knee linkage)")
    root = ET.parse(urdf).getroot()
    links = {lk.get("name"): lk for lk in root.findall("link")}
    try:
        read_legs(urdf)
        kin = QuadKinematics(urdf)
    except (ValueError, KeyError) as e:
        rep.err(f"cannot build the leg model: {e}",
                "use the CAD export (urdf/quadruped_cad.urdf) with its LOOP comments and foot links")
        return False
    rep.ok("4 legs, feet, and both knee loops per leg close in the CAD pose")
    for n, leg in kin.legs.items():
        if abs(leg.L1 - 0.15) > 0.002 or abs(leg.L2 - 0.15) > 0.002:
            rep.info(f"{n}: thigh {leg.L1 * 1000:.1f} mm, shin {leg.L2 * 1000:.1f} mm (expected 150/150)")
    total_ok = True
    for name, lk in links.items():
        inert = lk.find("inertial")
        if inert is None or inert.find("mass") is None:
            rep.warn(f"link {name} has no <inertial>/<mass>", "it will count as 0 kg in the COM maths")
            total_ok = False
            continue
        if float(inert.find("mass").get("value")) <= 0:
            rep.err(f"link {name} has mass <= 0")
            total_ok = False
        ie = inert.find("inertia")
        if ie is not None and min(float(ie.get(k, 0)) for k in ("ixx", "iyy", "izz")) <= 0:
            rep.err(f"link {name}: inertia has a zero/negative diagonal")
            total_ok = False
    if total_ok:
        rep.ok(f"{len(links)} links, all with mass > 0 and valid inertia")
    return True


def mass_table(rep, kin, items):
    rep.section("2. Mass table")
    groups = {"body (base_link)": 0.0}
    for leg in LEG_NAMES:
        groups[f"leg {leg} (incl. linkage)"] = 0.0
    payload = 0.0
    for link, (m, _, _) in kin.inertials.items():
        if link.startswith("payload_"):
            payload += m
        elif link[:2] in LEG_NAMES and link[2] == "_":
            groups[f"leg {link[:2]} (incl. linkage)"] += m
        else:
            groups["body (base_link)"] += m
    for k, v in groups.items():
        rep.info(f"{k:28s} {v:6.3f} kg")
    for it in items:
        rep.info(f"payload {it['name']:20s} {it['mass']:6.3f} kg  at ({it['xyz'][0]:+.3f}, {it['xyz'][1]:+.3f}, "
                 f"{it['xyz'][2]:+.3f}) m")
    total = kin.total_mass
    rep.info(f"{'TOTAL':28s} {total:6.3f} kg   (payload {payload:.3f} kg)")
    rep.info("CAD masses assume SOLID printed parts and 0.165 kg servos -- weigh the robot and correct payload.yaml")
    return total


def check_payload(rep, items):
    rep.section("4. Payload placement")
    if not items:
        rep.info("no payload items (bare robot)")
        return
    for it in items:
        x, y, z = it["xyz"]
        if not (BODY_SHELL["x"][0] <= x <= BODY_SHELL["x"][1] and BODY_SHELL["y"][0] <= y <= BODY_SHELL["y"][1]):
            rep.warn(f"'{it['name']}' centre ({x:+.3f}, {y:+.3f}) is outside the body footprint",
                     "check sign/units of xyz (metres! +X forward, +Y left, +Z up)")
        elif z > BODY_SHELL["z"][1]:
            rep.ok(f"'{it['name']}' sits on top of the body (z = {z:.3f} m)")
        else:
            rep.ok(f"'{it['name']}' is inside the body shell")
        if it["mass"] > 2.0:
            rep.warn(f"'{it['name']}' weighs {it['mass']:.2f} kg -- typo? (kg, not g)")


def check_com(rep, kin, ctrl):
    rep.section("3. Centre of mass (standing pose)")
    com, _ = kin.center_of_mass(ctrl.stand_angles)
    feet = np.array([kin.legs[n].fk([ctrl.stand_angles[j] for j in kin.legs[n].joint_names]) for n in LEG_NAMES])
    centre = feet.mean(axis=0)
    half_l = (feet[:, 0].max() - feet[:, 0].min()) / 2
    half_w = (feet[:, 1].max() - feet[:, 1].min()) / 2
    dx, dy = (com[0] - centre[0]) * 1000, (com[1] - centre[1]) * 1000
    rep.info(f"COM = ({com[0] * 1000:+.1f}, {com[1] * 1000:+.1f}, {com[2] * 1000:+.1f}) mm in base_link, "
             f"height above feet {(com[2] - centre[2]) * 1000:.0f} mm")
    rep.info(f"feet rectangle: {2 * half_l * 1000:.0f} mm long x {2 * half_w * 1000:.0f} mm wide; "
             f"auto stance shift = {ctrl.p.stance_x_shift * 1000:+.1f} mm (forward +)")
    if abs(dy) > 5:
        rep.warn(f"COM is {dy:+.1f} mm to the {'left' if dy > 0 else 'right'} of the feet centre",
                 "the trot tips to that side (no hip roll to correct it): balance the payload so y ~ 0")
    else:
        rep.ok(f"COM sideways offset {dy:+.1f} mm (< 5 mm)")
    if abs(dx) > 3:
        rep.warn(f"COM is {dx:+.1f} mm {'ahead of' if dx > 0 else 'behind'} the feet centre after auto-shift")
    else:
        rep.ok(f"COM fore/aft offset {dx:+.1f} mm after auto-shift")


def _servo_torques(kin, leg, q, force):
    """Static servo torques (hip, drive) [Nm] for a ground force on the foot (base_link, N)."""
    L = kin.legs[leg]
    h = 1e-6
    p0 = L.fk(q)
    J = np.zeros((3, 2))
    for i in range(2):
        dq = np.array(q, dtype=float)
        dq[i] += h
        J[:, i] = (L.fk(dq) - p0) / h
    tau = J.T @ force                       # generalised torques in (q_hip, q_knee) = (phi_t, k)
    phi_t, k = L.absolute(q)
    return L.linkage.servo_torques(phi_t, k, tau[0], tau[1])


def servo_torques(rep, kin, ctrl, total, stall, foot_load):
    rep.section(f"5. Holding torque per SERVO (one foot carries {foot_load:.0%} of {total:.2f} kg)")
    force = np.array([0.0, 0.0, foot_load * total * G])
    rep.info(f"foot force {force[2]:.1f} N, servo stall torque {stall:.2f} Nm (--stall to change)")
    rep.info("checked at the stand pose and at both ends of a full-length stance step")
    worst, worst_name = 0.0, ""
    rep.info(f"{'servo':10s} {'stand':>8s} {'worst step':>11s} {'% stall':>8s}")
    for leg in LEG_NAMES:
        L = kin.legs[leg]
        q_st = np.array([ctrl.stand_angles[j] for j in L.joint_names])
        base = L.fk(q_st)
        rows = np.zeros((3, 2))
        for r, dx in enumerate((0.0, -ctrl.p.max_step_length / 2, ctrl.p.max_step_length / 2)):
            q, _ = L.ik(base + [dx, 0, 0])
            t = _servo_torques(kin, leg, q, force)
            rows[r] = np.abs(t) if t is not None else np.inf
        for i, s in enumerate(("hip", "drive")):
            w = rows[:, i].max()
            pct = w / stall * 100
            if pct > worst:
                worst, worst_name = pct, f"{leg}_{s}"
            flag = "" if pct < 40 else ("  <-- high" if pct < 70 else "  <-- TOO HIGH")
            rep.info(f"{leg + '_' + s:10s} {rows[0, i]:6.2f}Nm {w:8.2f}Nm {pct:7.0f}%{flag}")
    if worst >= 70:
        rep.err(f"{worst_name} needs {worst:.0f}% of stall torque just to hold the body",
                "remove weight, raise the servo voltage (more torque), or stand a bit taller")
    elif worst >= 40:
        rep.warn(f"{worst_name} needs {worst:.0f}% of stall torque", "walk slowly, check servo temperature by hand")
    else:
        rep.ok(f"worst servo needs {worst:.0f}% of stall torque (< 40%, comfortable)")
    rep.info("the drive servo works THROUGH the linkage: its torque = knee torque / (crank turn per knee turn)")


def check_poses(rep, kin, ctrl, hw, speed):
    rep.section("6. Poses, knee linkage and servo range")
    max_dev = max(abs(v) for v in ctrl.stand_angles.values())
    if max_dev > math.radians(5):
        rep.warn(f"stand pose is {math.degrees(max_dev):.1f} deg from joint zero (the servo centre pose)",
                 "fine, but the servos then stand off-centre; 0.1407 m = exactly the zero pose")
    else:
        rep.ok(f"stand pose = joint zero within {math.degrees(max_dev):.1f} deg (servos near their centre)")
    for name, h in (("sit", ctrl.p.sit_height), ("stand", ctrl.p.stand_height)):
        angles, bad = kin.solve(ctrl._foot_targets(h))
        if bad:
            rep.err(f"{name}_height {h} m is not reachable / locks the knee linkage for legs {bad}",
                    f"knee must stay {math.degrees(KNEE_MIN):.0f}..{math.degrees(KNEE_MAX):.0f} deg: "
                    "lowest ~0.075, highest ~0.22")
        else:
            k = math.degrees(angles["fl_knee"]) + 96.0
            rep.ok(f"{name}_height {h} m reachable (knee {k:.0f} deg)")

    # run the gait offline: forward, turn, backward -> servo angle range and speed
    from QuadPkg.gait.controller import GaitController
    from QuadPkg.hardware.servo_map import joints_to_servos, JOINT_ORDER
    c = GaitController(kin, ctrl.p)
    c.reset({j: 0.0 for j in kin.joint_names})
    c.set_mode("stand")
    dt, prev = 0.02, None
    lo, hi, vmax, refused = np.full(8, np.inf), np.full(8, -np.inf), np.zeros(8), 0
    for vx, wz, secs in ((0, 0, 6), (ctrl.p.max_vx, 0, 6), (0, ctrl.p.max_wz, 5),
                         (ctrl.p.max_vx, ctrl.p.max_wz, 4), (-ctrl.p.max_vx, 0, 4), (0, 0, 3)):
        c.set_command(vx, 0.0, wz)
        for _ in range(int(secs / dt)):
            a = c.update(dt)
            s, bad = joints_to_servos(kin, np.array([a[j] for j in JOINT_ORDER]))
            refused += len(bad)
            if bad:
                continue
            lo, hi = np.minimum(lo, s), np.maximum(hi, s)
            if prev is not None:
                vmax = np.maximum(vmax, np.abs(s - prev) / dt)
            prev = s
    if refused or c.unreachable_count:
        rep.err(f"gait asked for {refused + c.unreachable_count} unreachable leg poses",
                "lower max_step_length / step_height, or use a stand_height nearer 0.14")
    else:
        rep.ok("whole test walk (forward, turn, back) stays inside the joint limits and linkage range")
    us_per_deg = float(hw.get("us_per_deg", 7.407))
    half = (int(hw.get("pulse_max_us", 2500)) - int(hw.get("pulse_min_us", 500))) / 2 / us_per_deg
    need = max(np.degrees(np.abs(lo)).max(), np.degrees(np.abs(hi)).max())
    rep.info(f"servo angle used while walking: hip {np.degrees(lo[0::2].min()):+.0f}..{np.degrees(hi[0::2].max()):+.0f} "
             f"deg, drive {np.degrees(lo[1::2].min()):+.0f}..{np.degrees(hi[1::2].max()):+.0f} deg "
             f"(servo can do +-{half:.0f} deg, us_per_deg {us_per_deg})")
    if need > half - 10:
        rep.err("the gait gets within 10 deg of the servo's end of travel", "check us_per_deg / offsets")
    peak = vmax.max()
    rep.info(f"peak servo speed: hip {vmax[0::2].max():.2f} rad/s, drive {vmax[1::2].max():.2f} rad/s "
             f"(servo no-load {speed:.1f} rad/s)")
    if peak > 0.7 * speed:
        rep.warn(f"gait needs {peak / speed:.0%} of the servo's no-load speed -- legs will lag",
                 "longer gait_period or smaller step_height / max_step_length")
    else:
        rep.ok(f"gait needs {peak / speed:.0%} of the servo's no-load speed")


def main(argv=None):
    d_urdf, d_payload, d_params, d_hw = _defaults()
    ap = argparse.ArgumentParser(prog="check_robot", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--urdf", default=d_urdf)
    ap.add_argument("--payload", default=d_payload)
    ap.add_argument("--params", default=d_params)
    ap.add_argument("--hardware", default=d_hw)
    ap.add_argument("--stall", type=float, default=15.7)
    ap.add_argument("--speed", type=float, default=5.2)
    ap.add_argument("--foot-load", type=float, default=0.60)
    ap.add_argument("--add", nargs=5, action="append", default=[], metavar=("NAME", "KG", "X", "Y", "Z"))
    ap.add_argument("--remove", action="append", default=[])
    argv = sys.argv[1:] if argv is None else argv
    if "--ros-args" in argv:
        argv = argv[:argv.index("--ros-args")]
    a = ap.parse_args(argv)

    rep = Report()
    print(f"URDF    : {a.urdf}\npayload : {a.payload or '(none)'}\nparams  : {a.params}")
    if not check_structure(rep, a.urdf):
        print("\nModel errors -- fix those first.")
        return 2
    items = payload_items(a.payload, a.add, a.remove)
    kin = QuadKinematics(build_xml(a.urdf, items))
    params = load_params(a.params)
    params.stance_x_shift = float("nan")              # always auto-centre, like the controller
    ctrl = GaitController(kin, params)
    hw = {}
    if a.hardware and os.path.exists(a.hardware):
        from QuadPkg.hardware.servo_map import load_hardware_yaml
        hw = load_hardware_yaml(a.hardware)
    total = mass_table(rep, kin, items)
    check_com(rep, kin, ctrl)
    check_payload(rep, items)
    servo_torques(rep, kin, ctrl, total, a.stall, a.foot_load)
    check_poses(rep, kin, ctrl, hw, a.speed)
    print(f"\nRESULT: {rep.n_err} error(s), {rep.n_warn} warning(s)")
    return 2 if rep.n_err else (1 if rep.n_warn else 0)


if __name__ == "__main__":
    sys.exit(main())
