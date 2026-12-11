"""
servo_tool.py -- setup & calibration of the 8 PWM servos (no ROS needed, robot launch must be STOPPED).

    ros2 run QuadPkg servo_tool <command> [options]

Servo names: fl_hip fl_drive fr_hip fr_drive rl_hip rl_drive rr_hip rr_drive
             (fl_knee etc. are accepted for the drive servos)

Commands, in the order you use them the first time (docs/05_real_robot_bringup.md):
  ping                 is the ESP32 there, does it accept the pin list from hardware.yaml?
  center [SERVO ...]   output EXACTLY center_us (1500 us) on all (or the named) servos and hold.
                       -> mount the horns / legs in the reference pose while this runs.
  travel SERVO DEG     horn only, NO leg: swing the servo +DEG / -DEG around the centre, so you can
                       check us_per_deg with a protractor (270 deg servo: 7.41, 180 deg: 11.11).
  teach                EASIEST: interactive. Type `fl_hip 95`, `all 90`, ... (ABSOLUTE servo angles
                       0..180, 90 = middle), watch the legs, type `save` when the robot is in the
                       standing pose -> that pose becomes the zero. Then teleop etc. work as normal.
  set SERVO|all DEG    one-shot absolute angle (0..180, 90 = middle) and hold.
  show                 print the absolute angle every servo is holding now.
  zero                 same idea with arrow-style keys: starts from what the servos hold now (e.g. after `center`
                       with the legs mounted standing); nudge any servo with the keys until all 4 legs
                       stand right, press S -> that pose is the standing zero (offset_us + calibrated: true).
  setzero              same, no keys: save the pulses held RIGHT NOW as the standing zero.
  angle SERVO|all DEG  move servo(s) to DEG from the standing zero and hold (+ = leg forward / knee bends).
  calib  [--write F]   all servos to the reference pose; trim each servo's offset_us live with the
                       keyboard until every leg matches the template; S saves offset_us +
                       `calibrated: true` into F (use your SOURCE yaml, see below).
  jog SERVO DEG [--write F]   from the reference pose move ONE servo by DEG and back; tells you what you
                       should see; answer n and it flips that servo's `direction` in F.
  ref                  glide all servos to the reference pose (= standing, joints 0) and hold.
  start                glide to start_pose (the crouch the bridge assumes at power-up) and hold.
  pulse SERVO US       raw pulse width on one servo (others keep what they had). Expert use.
  limp                 stop all pulses -> servos go limp. SUPPORT THE ROBOT.

Options
  --config FILE   hardware.yaml to read  (default: the installed one)
  --port PORT     override the serial port

Saving: by default into the SOURCE config (<ws>/src/QuadPkg/config/hardware.yaml), which the tools and
robot.launch.py read directly -- no rebuild needed. --write FILE / --config FILE to override.

WITHOUT FEEDBACK the tool only knows what it sent. The ESP32 remembers the pulses it is outputting,
so consecutive commands glide smoothly; the FIRST command after limp/power-up jumps at full speed.
"""
import argparse
import math
import os
import select
import sys
import termios
import threading
import time
import tty

import numpy as np

from QuadPkg.hardware.esp32_link import Esp32Link
from QuadPkg.hardware.servo_map import (MOTION_HINT, SERVO_ORDER, ServoMap, joints_to_servos, load_hardware_yaml,
                                        write_yaml_value)

GLIDE_SPEED = 0.5      # rad/s of servo angle for tool moves


def default_config():
    from QuadPkg.description.robot_description import config_path
    return config_path("hardware.yaml")


def servo_index(name):
    name = name.strip().lower().replace("knee", "drive")
    if name not in SERVO_ORDER:
        sys.exit(f"unknown servo '{name}'. Use one of: {' '.join(SERVO_ORDER)}")
    return SERVO_ORDER.index(name)


class Tool:
    def __init__(self, cfg_path, port=None):
        self.cfg_path = cfg_path
        self.p = load_hardware_yaml(cfg_path)
        self.map = ServoMap.from_params(self.p)
        port = port or self.p.get("port", "/dev/ttyUSB0")
        baud = int(self.p.get("baud", 921600))
        print(f"config: {cfg_path}\nport:   {port} @ {baud}")
        self.link = Esp32Link(port, baud, log=lambda m: print("  " + m))
        hello = self.link.hello(timeout=4.0)
        if hello is None:
            sys.exit("ESP32 not answering. Firmware flashed (firmware/README.md)? Robot launch stopped? Port?")
        print(f"ESP32 firmware v{hello[1]}, protocol v{hello[0]}")
        st = self.link.wait_state(timeout=0.3)
        self.pulses = None                         # what the servos are getting now (us)
        if st is not None and st.configured and len(st.pulses) == 8 and all(st.outputs):
            self.pulses = np.array(st.pulses, dtype=float)
            print("servos are powered and holding -> moves will start from their current pulses")
        else:
            r = self.link.configure(self.map.pins, int(self.p.get("pwm_hz", 50)), int(self.p.get("state_hz", 20)),
                                    int(self.p.get("watchdog_ms", 500)), bool(self.p.get("watchdog_outputs_off", False)),
                                    self.map.pulse_min, self.map.pulse_max)
            if r is None:
                sys.exit("ESP32 did not answer CONFIG")
            if not r[0]:
                sys.exit(f"ESP32 refused pins {[f'{SERVO_ORDER[i]}=GPIO{self.map.pins[i]}' for i in r[1] if i < 8]}"
                         " (GPIO 6-11 flash, 34-39 input-only, 1/3 USB serial)")

    # ------------------------------------------------------------ low level
    def send(self, pulses):
        self.link.set_pulses(np.clip(pulses, self.map.pulse_min, self.map.pulse_max).tolist())

    def go(self, target_us, speed=GLIDE_SPEED):
        """Glide (if we know where we are) or jump (first command) to target pulses, outputs on."""
        target_us = np.clip(np.asarray(target_us, dtype=float), self.map.pulse_min, self.map.pulse_max)
        if self.pulses is None:
            print("!! first command since power-up/limp: servos JUMP to the target at full speed")
            self.send(target_us)
            time.sleep(0.05)
            r = self.link.outputs(True)
            if r is None or not r[0]:
                sys.exit(f"ESP32 refused to switch outputs on: {r}")
            self.pulses = target_us.copy()
            time.sleep(0.8)
            return
        start = self.pulses.copy()
        dist = np.max(np.abs(target_us - start)) / self.map.us_per_rad
        steps = max(1, int(dist / speed * 50))
        for k in range(1, steps + 1):
            self.pulses = start + (target_us - start) * k / steps
            self.send(self.pulses)
            time.sleep(0.02)
        self.pulses = target_us.copy()

    def hold(self, msg="holding. Ctrl-C to quit (the servos KEEP holding; `servo_tool limp` releases)"):
        print(msg)
        try:
            while True:
                self.send(self.pulses)
                time.sleep(0.1)
        except KeyboardInterrupt:
            print()

    # ---------------- ABSOLUTE servo angles: 0..180 deg, 90 = middle (1500 us) ----------------
    def abs_to_pulse(self, deg):
        return self.map.center + (float(deg) - 90.0) * self.map.us_per_rad * math.pi / 180.0

    def pulse_to_abs(self, us):
        return 90.0 + (np.asarray(us, dtype=float) - self.map.center) / (self.map.us_per_rad * math.pi / 180.0)

    def abs_range(self):
        return float(self.pulse_to_abs(self.map.pulse_min)), float(self.pulse_to_abs(self.map.pulse_max))

    def set_abs(self, name, deg):
        """Move servo(s) to an ABSOLUTE servo angle (0..180, 90 = middle). No calibration/direction applied."""
        lo, hi = self.abs_range()
        if not lo - 1e-6 <= deg <= hi + 1e-6:
            print(f"!! {deg} deg is outside the servo's range {lo:.0f}..{hi:.0f} deg")
            return False
        t = self.pulses.copy() if self.pulses is not None else self.ref_pulses()   # saved pose, not 90
        idx = range(8) if name.lower() == "all" else [servo_index(name)]
        for i in idx:
            t[i] = self.abs_to_pulse(deg)
        self.go(t)
        return True

    def show(self):
        if self.pulses is None:
            print("  (nothing held yet -- outputs off)")
            return
        absd = self.pulse_to_abs(self.pulses)
        for i, n in enumerate(SERVO_ORDER):
            print(f"  {i + 1}. {n:9s} {absd[i]:6.1f} deg   ({self.pulses[i]:.0f} us)")

    def teach(self, write):
        """Interactive: type angles, watch the robot, `save` = this pose is the standing zero."""
        print(TEACH_HELP.format(lo=self.abs_range()[0], hi=self.abs_range()[1]))
        # teach starts from the SAVED standing pose (offset_us in hardware.yaml), not from 90 deg
        if self.pulses is None:
            print("loading the SAVED standing pose into all 8 servos (first move after power-up = jump)")
            self.go(self.ref_pulses())
        else:
            print("servos are already holding a pose -- starting from that")
        self.show()
        stop = threading.Event()

        def keep_alive():                     # keeps the ESP32 watchdog quiet while you think
            while not stop.is_set():
                if self.pulses is not None:
                    self.send(self.pulses)
                time.sleep(0.2)

        threading.Thread(target=keep_alive, daemon=True).start()
        try:
            while True:
                try:
                    line = input("teach> ").strip().lower()
                except EOFError:
                    break
                if not line:
                    continue
                words = line.replace("=", " ").split()
                cmd = words[0]
                if cmd in ("q", "quit", "exit"):
                    break
                if cmd in ("show", "s", "list"):
                    self.show()
                elif cmd == "save":
                    if self.pulses is None:
                        print("  nothing held yet")
                        continue
                    self.show()
                    ok = input("  Robot in the STANDING pose (thigh 48 deg back, foot under the hip)? "
                               "save as zero? [y/n] ").strip().lower()
                    if ok.startswith("y"):
                        self.setzero(write)
                        print("  next: `servo_tool jog <servo> 10` for every servo to check directions")
                elif cmd == "load":
                    self.go(self.ref_pulses())
                    print("  back to the SAVED standing pose")
                    self.show()
                elif cmd == "limp":
                    self.link.outputs(False)
                    self.pulses = None
                    print("  outputs OFF (limp)")
                elif cmd in ("help", "?"):
                    print(TEACH_HELP.format(lo=self.abs_range()[0], hi=self.abs_range()[1]))
                elif len(words) == 2 and (cmd == "all" or cmd.replace("knee", "drive") in SERVO_ORDER
                                          or cmd in [str(i) for i in range(1, 9)]):
                    name = SERVO_ORDER[int(cmd) - 1] if cmd.isdigit() and 1 <= int(cmd) <= 8 else cmd
                    try:
                        deg = float(words[1])
                    except ValueError:
                        print("  usage: <servo|1-8|all> <degrees 0..180>")
                        continue
                    if self.set_abs(name, deg):
                        print(f"  {name} -> {deg:.1f} deg")
                else:
                    print("  ? type `help`")
        finally:
            stop.set()
            if self.pulses is not None:
                print("servos keep holding this pose (ESP32). `servo_tool limp` releases them.")

    def ref_pulses(self):
        return self.map.angle_to_pulse(np.zeros(8))

    # ------------------------------------------------------------ commands
    def ping(self):
        print("pins accepted:", ", ".join(f"{n}=GPIO{p}" for n, p in zip(SERVO_ORDER, self.map.pins)))
        st = self.link.wait_state(timeout=1.0)
        if st is None:
            print("no STATE frame (unexpected)")
            return
        print(f"outputs on: {st.outputs[:8]}   watchdog fired: {st.watchdog}"
              + (f"   battery {st.vbat:.2f} V" if st.vbat > 0 else "   (no battery sensing wired)"))

    def center(self, names):
        idx = [servo_index(n) for n in names] if names else list(range(8))
        target = self.pulses.copy() if self.pulses is not None else np.full(8, self.map.center)
        target[idx] = self.map.center
        print(f"centre = {self.map.center:.0f} us on: {', '.join(SERVO_ORDER[i] for i in idx)}  (offsets IGNORED)")
        if self.pulses is None and len(idx) < 8:
            print("(the other servos also get 1500 us -- outputs are switched on together)")
        self.go(target)
        self.hold("Now mount each horn/leg in the REFERENCE pose (template!) at the nearest spline tooth.\n"
                  "Ctrl-C when done (servos keep holding).")

    def travel(self, name, deg):
        i = servo_index(name)
        input(f"{name}: HORN ONLY, no leg/linkage attached? Mark the horn's position. ENTER to start, Ctrl-C to abort ")
        base = np.full(8, self.map.center) if self.pulses is None else self.pulses.copy()
        base[i] = self.map.center
        self.go(base)
        us = deg * self.map.us_per_rad * math.pi / 180.0
        for sign in (+1, -1):
            t = base.copy()
            t[i] += sign * us
            self.go(t, speed=1.0)
            input(f"  at centre {sign * deg:+.0f} deg ({t[i]:.0f} us). Measure the horn angle from the centre "
                  "mark, ENTER ")
        self.go(base, speed=1.0)
        print(f"If the horn turned X deg instead of {deg} deg: us_per_deg = {self.map.us_per_rad * math.pi / 180:.3f}"
              f" * {deg} / X  -> put that in hardware.yaml `us_per_deg`.")

    def ref(self):
        self.go(self.ref_pulses())
        self.hold("REFERENCE pose: thigh 48 deg back, knee 96 deg, foot right under the hip axis "
                  "(hip axis -> foot centre 200.7 mm). Ctrl-C to quit.")

    def start(self):
        from QuadPkg.hardware.servo_map import start_pose_joints
        from QuadPkg.kinematics.leg_kinematics import QuadKinematics
        from QuadPkg.description.robot_description import load_robot_xml
        kin = QuadKinematics(load_robot_xml(None, ""))
        s, bad = joints_to_servos(kin, start_pose_joints(kin, self.p.get("start_pose", "sit")))
        if bad:
            sys.exit(f"start_pose unreachable for {bad}")
        self.go(self.map.angle_to_pulse(s))
        self.hold(f"start_pose '{self.p.get('start_pose', 'sit')}'. This is how the robot must be parked "
                  "before pressing M. Ctrl-C to quit.")

    def angle(self, name, deg):
        """Servo(s) to `deg` from the standing zero pose (calibration + direction applied), and hold."""
        t = self.pulses.copy() if self.pulses is not None else self.ref_pulses()
        s = self.map.pulse_to_angle(t)
        idx = range(8) if name.lower() == "all" else [servo_index(name)]
        for i in idx:
            s[i] = math.radians(deg)
        self.go(self.map.angle_to_pulse(s))
        self.hold(f"{name} at {deg:+.1f} deg from the standing zero. Ctrl-C to quit (servos keep holding)")

    def setzero(self, write):
        """Save whatever the servos are holding RIGHT NOW as the standing zero."""
        if self.pulses is None:
            sys.exit("servos are not holding anything -- run `servo_tool center` (or `angle`) first")
        off = np.round(self.pulses - self.map.center).astype(int)
        print("pulses now held: " + ", ".join(f"{n} {int(p)}" for n, p in zip(SERVO_ORDER, self.pulses)))
        self._save_offsets(write, off)

    def pulse(self, name, us):
        i = servo_index(name)
        t = self.pulses.copy() if self.pulses is not None else self.ref_pulses()
        t[i] = float(us)
        self.go(t)
        self.hold(f"{name} = {us} us")

    def limp(self):
        self.link.outputs(False)
        print("all outputs OFF -- servos limp (some digital servos keep holding without pulses: then cut power)")

    def jog(self, name, deg, write):
        i = servo_index(name)
        kind = SERVO_ORDER[i].split("_")[1]
        print(f"LIFT THE ROBOT (feet free). Going to the reference pose, then {name} {deg:+.0f} deg and back.")
        self.go(self.ref_pulses())
        time.sleep(0.5)
        s = np.zeros(8)
        s[i] = math.radians(deg)
        self.go(self.map.angle_to_pulse(s), speed=0.4)
        print(f"expected for POSITIVE: {MOTION_HINT[kind]}")
        time.sleep(0.8)
        self.go(self.ref_pulses(), speed=0.4)
        if write:
            ans = input("Did it move as expected (for a positive DEG)? [y/n] ").strip().lower()
            if ans.startswith("n"):
                d = list(self.map.direction)
                d[i] = -d[i]
                write_yaml_value(write, "direction", d)
                print(f"flipped direction of {name} -> {d[i]:+.0f} in {write}. Rebuild, then calib again "
                      "(offset_us keeps its value, but re-check it).")
            else:
                print("ok, direction kept")

    def calib(self, write, from_current=False):
        offsets = np.array(self.map.offset, dtype=float)
        if from_current and self.pulses is not None:     # start trimming from what is held now
            offsets = self.pulses - self.map.center
        sel = 0
        print(CALIB_HELP)
        self.go(self.map.center + offsets)
        old = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        changed = False
        try:
            while True:
                self.map.offset = offsets
                self.send(self.map.angle_to_pulse(np.zeros(8)))
                deg_per_us = 180.0 / math.pi / self.map.us_per_rad
                line = "  ".join(("[" if i == sel else " ") + f"{i + 1}:{n} {int(offsets[i]):+d}"
                                 + ("]" if i == sel else " ") for i, n in enumerate(SERVO_ORDER))
                sys.stdout.write("\r" + line + f"   ({deg_per_us:.2f} deg/us) ")
                sys.stdout.flush()
                if not select.select([sys.stdin], [], [], 0.1)[0]:
                    continue
                k = sys.stdin.read(1)
                step = {"+": 1, "=": 1, "-": -1, "_": -1, "]": 10, "[": -10}.get(k)
                if k and k in "12345678":
                    sel = int(k) - 1
                elif k in ("n", "\t"):
                    sel = (sel + 1) % 8
                elif k == "p":
                    sel = (sel - 1) % 8
                elif step:
                    offsets[sel] += step * self.map.direction[sel]   # + key = joint turns + (forward / bend)
                    changed = True
                elif k == "0":
                    offsets[sel] = 0
                    changed = True
                elif k == "s":
                    self._save_offsets(write, offsets)
                    changed = False
                elif k == "q":
                    break
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
            print()
        if changed:
            if input("save offsets? [y/n] ").strip().lower().startswith("y"):
                self._save_offsets(write, offsets)
        big = [f"{n} {int(o):+d}" for n, o in zip(SERVO_ORDER, offsets) if abs(o) * 180 / math.pi
               / self.map.us_per_rad > 10]
        if big:
            print(f"!! offsets above 10 deg: {big} -- remount that horn one spline tooth closer and re-trim")

    def _save_offsets(self, write, offsets):
        if not write:
            print("\n(no --write FILE given: values NOT saved. offset_us: "
                  f"[{', '.join(str(int(o)) for o in offsets)}])")
            return
        write_yaml_value(write, "offset_us", [int(round(o)) for o in offsets])
        write_yaml_value(write, "calibrated", True)
        print(f"\nsaved offset_us + calibrated: true -> {write}")
        if "/install/" in write:
            print("!! that is the INSTALLED copy: it is overwritten by the next colcon build. "
                  "Pass --write <ws>/src/QuadPkg/config/hardware.yaml")


CALIB_HELP = """
CALIBRATION -- robot LIFTED (on a box, feet free). All servos go to the REFERENCE pose:
    thigh 48 deg back from vertical, knee 96 deg, foot centre exactly below the hip axis, 200.7 mm away
    (use the printed template docs/calibration_template.pdf, or a plumb line + ruler).
  1 fl_hip  2 fl_drive  3 fr_hip  4 fr_drive  5 rl_hip  6 rl_drive  7 rr_hip  8 rr_drive
  1..8 / n / p   select servo          + / -   trim 1 us        ] / [   trim 10 us
  0              offset of this servo = 0                       s       save        q   quit
  Order: trim each HIP first (thigh angle), then that leg's DRIVE (knee angle).
"""


TEACH_HELP = """
TEACH -- set the standing zero by angle. Robot on a box, feet free.
  <servo> <deg>   one servo to an ABSOLUTE angle {lo:.0f}..{hi:.0f} deg (90 = middle of the servo)
                  servo = fl_hip fl_drive fr_hip fr_drive rl_hip rl_drive rr_hip rr_drive  or 1..8
  all <deg>       every servo to that angle          e.g.  all 90
  show            list the current angle of every servo
  load            go back to the SAVED standing pose (undo your changes)
  save            use the current pose as the STANDING ZERO (writes offset_us + calibrated: true)
  limp            outputs off        quit   leave (servos keep holding)
The pose you save MUST be the standing pose: thigh 48 deg back from vertical, knee 96 deg,
foot ball centre straight under the hip axis, 200.7 mm below it (docs/calibration_template.pdf).
"""


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    ap = argparse.ArgumentParser(prog="servo_tool", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", choices=["ping", "center", "travel", "teach", "set", "zero", "setzero", "calib",
                                        "jog", "ref", "start", "angle", "pulse", "show", "limp"])
    ap.add_argument("args", nargs="*")
    ap.add_argument("--config", default=None)
    ap.add_argument("--port", default=None)
    ap.add_argument("--write", default=None, help="SOURCE hardware.yaml to update (calib, jog)")
    a = ap.parse_args([x for x in argv if x != "--ros-args"])
    cfg = a.config or default_config()
    write = os.path.expanduser(a.write) if a.write else cfg      # default: save into the file we read
    tool = Tool(cfg, a.port)
    try:
        c, args = a.command, a.args
        if c == "ping":
            tool.ping()
        elif c == "center":
            tool.center(args)
        elif c == "travel":
            tool.travel(args[0], float(args[1]) if len(args) > 1 else 45.0)
        elif c == "calib":
            tool.calib(write)
        elif c == "teach":
            tool.teach(write)
        elif c == "set":
            if tool.set_abs(args[0], float(args[1])):
                tool.hold(f"{args[0]} at {float(args[1]):.1f} deg (absolute, 90 = middle). Ctrl-C to quit")
        elif c == "show":
            tool.show()
        elif c == "zero":
            tool.calib(write, from_current=True)
        elif c == "setzero":
            tool.setzero(write)
        elif c == "angle":
            tool.angle(args[0], float(args[1]))
        elif c == "jog":
            tool.jog(args[0], float(args[1]) if len(args) > 1 else 10.0, write)
        elif c == "ref":
            tool.ref()
        elif c == "start":
            tool.start()
        elif c == "pulse":
            tool.pulse(args[0], float(args[1]))
        elif c == "limp":
            tool.limp()
    except IndexError:
        sys.exit(f"missing argument for '{a.command}' -- see: ros2 run QuadPkg servo_tool --help")
    finally:
        tool.link.close()


if __name__ == "__main__":
    main()
