"""
controller.py -- the brain of the robot, written WITHOUT any ROS code.

Why no ROS here?  So the exact same logic can be:
  * unit-tested on any laptop with plain `python3`,
  * checked in a physics sim (tools/mujoco_check.py),
  * wrapped by the ROS 2 node (gait/gait.py) for Isaac Sim AND the real robot.

What it does every tick (e.g. 50 times per second):
  1. Smoothly move the body height toward SIT or STAND height.
  2. Smoothly move the walking velocity toward the commanded /cmd_vel.
  3. Advance the trot clock and work out where each foot should be.
  4. Run inverse kinematics -> 8 joint angles ({leg}_hip, {leg}_knee).

Frames: base_link from the URDF:  +X = forward, +Y = left, +Z = up -- the same as /cmd_vel
(linear.x = forward, angular.z = turn left), so no conversion is needed.

This robot has NO hip-roll servo: every foot moves only forward/back and up/down in its own
leg plane. Consequences:
  * no sideways walking: /cmd_vel linear.y is ignored (max_vy = 0),
  * turning = "tank steering": left feet take shorter (or backward) steps than right feet.
    The feet slip a little sideways while turning; keep max_wz modest.
"""
import math
from dataclasses import dataclass, field

import numpy as np



@dataclass
class GaitParams:
    # --- body pose -------------------------------------------------------
    stand_height: float = 0.1407  # base_link origin above the foot-ball centres when standing [m]
    sit_height: float = 0.085     # ... when crouching (the knee linkage can't fold further) [m]
    stance_x_shift: float = float("nan")  # forward/back foot shift; NaN = auto-centre feet under COM
    height_transition_time: float = 1.5   # seconds for sit <-> stand
    startup_time: float = 2.0     # seconds to blend from current joints to the start pose
    start_mode: str = "sit"       # pose reached after startup: "sit" (crouch) or "stand" (~ all joints 0)

    # --- trot ------------------------------------------------------------
    gait_period: float = 0.5      # one full step cycle [s]
    duty_factor: float = 0.6      # fraction of the cycle each foot is on the ground (>0.5 = all 4 feet down briefly)
    step_height: float = 0.04     # how high the swinging foot lifts [m]
    rear_step_scale: float = 1.0  # rear feet lift this many times higher than the front feet
    rear_height_offset: float = 0.0  # rear feet pushed this much lower [m]: pre-load against servo sag
    extend_fl: float = 0.0
    extend_fr: float = 0.0
    extend_rl: float = 0.0
    extend_rr: float = 0.0
    step_scale_left: float = 1.0   # robot curves LEFT -> make this > 1.0
    step_scale_right: float = 1.0
    lift_scale_fl: float = 1.0   # per-leg lift multiplier (dragging foot -> 1.3..1.6)
    lift_scale_fr: float = 1.0
    lift_scale_rl: float = 1.0
    lift_scale_rr: float = 1.0

    # --- body pose (gestures like "hello": /quad/body_pose [height_m, pitch_rad]) --------
    body_max_dz: float = 0.02            # body may go up/down this much from stand height [m]
    body_max_pitch: float = 0.15         # nose down (+) / up (-) limit [rad] (~8.6 deg). Checked: every
                                         # combination within these limits is reachable
    body_dz_rate: float = 0.06           # how fast the body moves up/down [m/s]
    body_pitch_rate: float = 0.6         # how fast it pitches [rad/s]
    max_step_length: float = 0.10 # safety clamp on foot travel per step [m]
    phase_offsets: dict = field(default_factory=lambda: {"fl": 0.0, "rr": 0.0, "fr": 0.5, "rl": 0.5})

    # --- real-robot helpers for the trot (servos give way under load) -------
    # swing_lift_frac: part of the swing spent going straight UP at the start and straight DOWN at the
    #   end (the foot only moves forward in between). 0 = old smooth arc. 0.25 = no toe scraping at lift-off.
    swing_lift_frac: float = 0.0
    # support_push: while feet are in the air, the legs still on the ground are commanded this much
    #   longer [m] -- cancels the sag of the 2 standing legs so the body doesn't drop/tilt each step.
    support_push: float = 0.0

    # --- gait pattern -----------------------------------------------------
    # "trot":  diagonal pairs swing together (2 feet carry the robot) -- faster, needs strong legs.
    # "crawl": ONE leg at a time, 3 feet always down; before each lift the body slides forward/back
    #          so its weight sits over those 3 feet. Slow, but every foot clearly lifts. Use it when
    #          the legs sag / drag under the robot's weight.
    gait_type: str = "trot"
    crawl_period: float = 4.0       # one full crawl cycle (every leg steps once) [s]
    crawl_order: str = "fl,fr,rl,rr"   # lift order; fronts together and rears together = least sliding
    crawl_shift: float = 0.03       # body slide before a lift [m]: front lift -> body back, rear lift -> forward
    crawl_swing_frac: float = 0.5   # part of each leg's quarter of the cycle spent in the air (rest = sliding)

    # --- velocity limits -------------------------------------------------
    max_vx: float = 0.25          # forward/back speed limit [m/s]
    max_vy: float = 0.0           # sideways speed limit [m/s] -- 0: no hip roll, can't strafe
    max_wz: float = 1.0           # turning speed limit [rad/s]
    max_lin_accel: float = 0.5    # how fast speed may change [m/s^2]
    max_ang_accel: float = 2.0    # [rad/s^2]
    cmd_deadband: float = 0.01    # commands smaller than this count as "stop"

    # --- real robot: knee (drive) servos answer later than hip servos ---------
    # Send the KNEE angles this many seconds earlier than the hip angles so both arrive together.
    # The new PWM servos give no position feedback, so this can't be measured automatically any
    # more: film the leg (slow motion) if you need it. 0 = off.
    knee_lead: float = 0.0

    # --- soft landing (legs with METAL servo discs: no plastic flex to soak up the touchdown) ---
    # Those legs lift off quicker and spend more of the swing coming down: fast down to
    # soft_land_height above the ground, then the last bit slowly. If the floor comes a little early
    # (body sag), the foot is already moving slowly when it hits. Same step height and stride.
    soft_land_legs: str = ""           # e.g. "fr,rr" (both right legs); "" = off
    soft_lift_frac: float = 0.2        # part of the swing used to lift (other legs: swing_lift_frac)
    soft_land_frac: float = 0.5        # part of the swing used to come down
    soft_land_height: float = 0.012    # slow zone above the ground [m]
    soft_land_split: float = 0.6       # part of the coming-down time spent in that slow zone

    # --- trick: shake hand (teleop H, or /quad/mode "shake"; only from STAND) ----------------
    # No hip roll -> the body can't lean sideways. Instead it slides BACK until the centre of mass is
    # shake_margin inside the triangle of the 3 other feet, then lifts the paw. If no slide up to
    # shake_max_shift gives that margin, the shake is refused (logged), the robot stays standing.
    shake_leg: str = "fl"             # paw to lift: fl (left hand) or fr (right hand)
    shake_margin: float = 0.025       # COM at least this far inside the support triangle [m]
    shake_max_shift: float = 0.08     # max body slide back [m]
    shake_paw_forward: float = 0.05   # paw held this far forward of its standing spot [m]
    shake_paw_up: float = 0.10        # ... and this high [m]. Reach limit ~0.11 (with forward 0.05);
                                      # MuJoCo: 0.10 -> paw ~100 mm up, tilt <= 2 deg, support feet stay down
    shake_amp: float = 0.02           # up/down shake amplitude [m]
    shake_freq: float = 1.5           # shakes per second
    shake_cycles: float = 3.0         # number of shakes
    shake_shift_time: float = 2.0     # seconds to slide back / forward
    shake_lift_time: float = 1.2      # seconds to raise / lower the paw

    # --- "hello" gesture (/quad/mode "hello", "hello_fl" or "hello_fr"; gamepad Y / X) ------------
    # 1. body leans away from the waving leg (feet slide forward/back + body rolls) so the weight
    #    sits over the other 3 feet,  2. that foot lifts up and forward,  3. it waves up/down,
    #    4. foot back down,  5. body back to the normal stand. Only starts from STAND.
    hello_leg: str = "fr"            # default leg for plain "hello" (fl or fr = a front leg)
    hello_shift_x: float = 0.05      # feet slide this much [m] (front leg waves -> body moves BACK)
    hello_roll: float = 0.015        # legs on the waving side this much longer, other side shorter [m]
    hello_pitch: float = 0.008       # legs at the waving end this much longer [m] (front wave = nose up a little)
    hello_reach: float = 0.03        # waving foot moves this much forward [m]
    hello_lift: float = 0.05         # ... and this much up [m]
    hello_wave_amp: float = 0.025    # wave: foot goes up/down by +- this much [m]
    hello_wave_period: float = 1.6   # seconds per wave (slow)
    hello_waves: int = 3             # number of waves
    hello_shift_time: float = 2.5    # seconds to lean over (and to lean back at the end)
    hello_lift_time: float = 1.5     # seconds to lift the foot (and to put it down)


def smoothstep(s):
    """0 -> 1 S-curve with zero slope at both ends (no jerks)."""
    s = min(max(s, 0.0), 1.0)
    return s * s * (3.0 - 2.0 * s)


def _approach(current, target, max_delta):
    """Move `current` toward `target` by at most `max_delta` (rate limiter)."""
    delta = np.clip(target - current, -max_delta, max_delta)
    return current + delta


class GaitController:
    STARTUP, SIT, STAND, WALK, SHAKE, HELLO = "STARTUP", "SIT", "STAND", "WALK", "SHAKE", "HELLO"

    def __init__(self, kinematics, params=None):
        self.kin = kinematics
        self.p = params or GaitParams()
        self.sway_residual = 0.0        # crawl body slide left over after stopping, faded out smoothly
        self.body_target = np.zeros(2)  # (height offset [m], pitch [rad]) wanted
        self.body = np.zeros(2)         # smoothed, actually applied

        # Where each foot rests when standing still (x, y only; z comes from height).
        # y is fixed by the leg plane; x starts right under the hip.
        self.nominal_xy = {name: leg.neutral_foot[:2].copy() for name, leg in self.kin.legs.items()}
        if math.isnan(self.p.stance_x_shift):
            self.p.stance_x_shift = self._auto_center_shift()
        for name in self.nominal_xy:
            self.nominal_xy[name][0] += self.p.stance_x_shift
        # turning centre = middle of the four feet
        self.feet_centre = np.mean(list(self.nominal_xy.values()), axis=0)

        self.sit_angles = self._pose_angles(self.p.sit_height)
        self.stand_angles = self._pose_angles(self.p.stand_height)

        start = str(self.p.start_mode).strip().lower()
        self.mode_request = start if start in ("sit", "stand") else "sit"
        self._start_height = self.p.stand_height if self.mode_request == "stand" else self.p.sit_height
        self._start_pose = self.stand_angles if self.mode_request == "stand" else self.sit_angles

        self.state = self.STARTUP
        self.height = self._start_height
        self._h_from = self._h_to = self._start_height
        self._h_t = 1.0
        self._startup_t = 0.0
        self._start_angles = {j: 0.0 for j in self.kin.joint_names}

        self.target_vel = np.zeros(3)   # (vx, vy, wz) in base_link
        self.vel = np.zeros(3)          # smoothed version actually used
        self.phase = 0.0
        self.unreachable_count = 0
        self.last_angles = dict(self._start_pose)

        # shake-hand trick state
        self.trick_request = None       # "shake" when asked, cleared when started / refused
        self.trick_message = None       # last start / refuse message (the ROS node logs it)
        self._shake = None              # running sequence (dict), None = not shaking

        # hello gesture state
        self.hello_request = None       # leg name waiting to wave, or None
        self._hello_leg = None
        self._hello_t = 0.0
        self._hello_blend = None        # (offsets, seconds) to fade from after an early stop
        self._last_offsets = None

    # ------------------------------------------------------------------ setup helpers
    def _foot_targets(self, height, offsets=None):
        targets = {}
        for name, xy in self.nominal_xy.items():
            t = np.array([xy[0] + self.sway_residual, xy[1], -height])
            if name.startswith("r"):
                t[2] -= self.p.rear_height_offset
            t[2] -= getattr(self.p, f"extend_{name}", 0.0)
            if np.any(self.body):
                # body up by dz -> feet lower; nose down by pitch -> front feet come up, rear go down
                t[2] += -self.body[0] + (xy[0] - self.feet_centre[0]) * math.tan(self.body[1])
            if offsets is not None:
                t = t + offsets[name]
            targets[name] = t
        return targets

    def _pose_angles(self, height):
        angles, _ = self.kin.solve(self._foot_targets(height))
        return angles

    def _auto_center_shift(self):
        """Shift all feet forward/back so the middle of the 4 feet sits under the COM.
        In a trot only 2 diagonal feet hold the robot; if the COM is not on that
        diagonal line the body tips every step. (Front hips are at x=+0.165, rear at -0.203,
        so the feet's middle is NOT at x=0.)"""
        shift = 0.0
        for _ in range(4):  # COM moves a little as the legs move -> iterate
            for name, leg in self.kin.legs.items():
                self.nominal_xy[name][0] = leg.neutral_foot[0] + shift
            com, _ = self.kin.center_of_mass(self._pose_angles(self.p.stand_height))
            centre_x = np.mean([xy[0] for xy in self.nominal_xy.values()])
            shift += com[0] - centre_x
        for name, leg in self.kin.legs.items():
            self.nominal_xy[name][0] = leg.neutral_foot[0]
        return shift

    # ------------------------------------------------------------------ inputs
    def reset(self, start_angles=None):
        """(Re)start: blend from `start_angles` (e.g. measured joints) to the start pose
        (stand or sit, see GaitParams.start_mode)."""
        self.state = self.STARTUP
        self._startup_t = 0.0
        if start_angles:
            self._start_angles = {j: float(start_angles.get(j, 0.0)) for j in self.kin.joint_names}

    def set_mode(self, mode):
        mode = mode.strip().lower()
        if mode in ("sit", "stand", "stop"):
            if mode != "stop":
                self.mode_request = mode
            self.trick_request = None
            self.hello_request = None
            if self._shake is not None:
                self._shake_abort()     # put the paw down and slide back first
            if self.state == self.HELLO:
                self._hello_finish_early()      # put the foot down and lean back, then obey
        elif self._shake is not None or self.state == self.HELLO:
            pass                        # a trick is already running: ignore repeat presses (no queued 2nd one)
        elif mode == "shake":
            self.trick_request = "shake"
        elif mode.startswith("hello"):
            leg = mode[6:].strip() if len(mode) > 6 else str(self.p.hello_leg).strip().lower()
            if leg in self.kin.legs:
                self.hello_request = leg      # runs as soon as the robot stands still

    def set_body(self, dz, pitch):
        """Body height offset [m] (+ = up) and pitch [rad] (+ = nose down). Clamped, applied smoothly."""
        self.body_target = np.array([float(np.clip(dz, -self.p.body_max_dz, self.p.body_max_dz)),
                                     float(np.clip(pitch, -self.p.body_max_pitch, self.p.body_max_pitch))])

    def set_command(self, vx, vy, wz):
        """ROS /cmd_vel (x forward, y left, z turn left) == base_link frame. vy is ignored
        (clipped to max_vy = 0) because the legs can't step sideways."""
        vx = float(np.clip(vx, -self.p.max_vx, self.p.max_vx))
        vy = float(np.clip(vy, -self.p.max_vy, self.p.max_vy))
        wz = float(np.clip(wz, -self.p.max_wz, self.p.max_wz))
        self.target_vel = np.array([vx, vy, wz])

    # ------------------------------------------------------------------ main tick
    def update(self, dt):
        """Advance by dt seconds. Returns dict joint_name -> angle [rad]."""
        p = self.p

        # ---- 0. startup blend (joint space) --------------------------------
        if self.state == self.STARTUP:
            self._startup_t += dt
            s = smoothstep(self._startup_t / p.startup_time)
            angles = {j: (1 - s) * self._start_angles[j] + s * self._start_pose[j]
                      for j in self.kin.joint_names}
            if s >= 1.0:
                self.state = self.STAND if self.mode_request == "stand" else self.SIT
                self.height = self._h_from = self._h_to = self._start_height
                self._h_t = 1.0
            self.last_angles = angles
            return angles

        # ---- 0b. body pose gesture (only applied while standing, smoothly) ---
        body_goal = self.body_target if self.state in (self.STAND, self.WALK) else np.zeros(2)
        self.body[0] = _approach(np.array([self.body[0]]), np.array([body_goal[0]]), p.body_dz_rate * dt)[0]
        self.body[1] = _approach(np.array([self.body[1]]), np.array([body_goal[1]]), p.body_pitch_rate * dt)[0]

        # ---- 1. body height (sit <-> stand), only when not walking ----------
        want_h = p.stand_height if self.mode_request == "stand" else p.sit_height
        if self.state not in (self.WALK, self.SHAKE, self.HELLO) and want_h != self._h_to:   # sit only after the paw is down
            self._h_from, self._h_to, self._h_t = self.height, want_h, 0.0
        if self._h_t < 1.0:
            self._h_t = min(1.0, self._h_t + dt / p.height_transition_time)
            self.height = self._h_from + (self._h_to - self._h_from) * smoothstep(self._h_t)
        settled = self._h_t >= 1.0
        standing_ready = settled and self.mode_request == "stand" and abs(self.height - p.stand_height) < 1e-6

        # ---- 1b. trick: shake hand (walking is ignored while it runs) --------
        if self._shake is None and self.trick_request == "shake":
            self.trick_request = None
            if self.state == self.HELLO:
                self.trick_message = "shake refused: hello is running"
            elif self.state == self.STAND and standing_ready and np.linalg.norm(self.vel) < 1e-3:
                self._shake_start()               # may refuse (see trick_message)
            else:
                self.trick_message = "shake refused: stand still first (T to stand, SPACE to stop)"
        if self._shake is not None:
            self.vel[:] = 0.0
            self.hello_request = None          # no hello queued behind a shake
            angles = self._shake_update(dt)
            self.last_angles = angles
            return angles

        # ---- 2. velocity smoothing -------------------------------------------
        goal = self.target_vel if (standing_ready and self.state != self.HELLO) else np.zeros(3)
        lin_acc, ang_acc = p.max_lin_accel, p.max_ang_accel
        if self._crawl:
            # foot positions = speed x stance time (~3 s in a crawl): change the speed slowly or every
            # foot on the ground slides at once. Keeps that slide under ~5 cm/s.
            t_stance = (1.0 - 0.25 * p.crawl_swing_frac) * p.crawl_period
            r = max(float(np.max(np.abs(np.array(list(self.nominal_xy.values())) - self.feet_centre)[:, 1])), 0.05)
            lin_acc = min(lin_acc, 0.05 / t_stance)
            ang_acc = min(ang_acc, 0.05 / (t_stance * r))
        self.vel[:2] = _approach(self.vel[:2], goal[:2], lin_acc * dt)
        self.vel[2] = _approach(self.vel[2], goal[2], ang_acc * dt)
        moving_cmd = np.linalg.norm(goal) > p.cmd_deadband
        moving_now = np.linalg.norm(self.vel) > p.cmd_deadband * 0.5

        # ---- 3. start / stop the trot ------------------------------------------
        offsets = None
        if self.state == self.STAND and standing_ready and self.hello_request:
            self.state, self._hello_leg, self._hello_t = self.HELLO, self.hello_request, 0.0
            self.hello_request, self._hello_blend, self._last_offsets = None, None, None
        if self.state == self.HELLO:
            self._hello_t += dt
            if self._hello_t >= self._hello_duration:
                self.state = self.STAND
            else:
                offsets = self._hello_offsets(self._hello_t)
                if self._hello_blend is not None:     # early stop: fade over 0.5 s, no jump
                    old, bt = self._hello_blend
                    bt += dt
                    w = smoothstep(bt / 0.5)
                    offsets = {n: (1 - w) * old[n] + w * offsets[n] for n in offsets}
                    self._hello_blend = None if w >= 1.0 else (old, bt)
            self._last_offsets = offsets
        elif self.state != self.WALK:
            self.state = self.STAND if standing_ready else self.SIT
            if standing_ready and moving_cmd:
                self.state = self.WALK
                # crawl starts where the body slide is exactly zero -> no jump
                self.phase = self._crawl_zero_phase() if self._crawl else 0.0
        if self.state != self.WALK and self.sway_residual != 0.0:
            self.sway_residual = float(_approach(np.array([self.sway_residual]), np.zeros(1), 0.05 * dt)[0])
        if self.state == self.WALK:
            self.phase = (self.phase + dt / self._period) % 1.0
            ahead = (self.phase + p.knee_lead / self._period) % 1.0
            if (not moving_cmd and not moving_now and self._all_feet_down(self.phase)
                    and self._all_feet_down(ahead) and self._may_stop()):
                # stop only when all 4 feet are on the ground -- also at the knee_lead look-ahead,
                # otherwise a knee that was already lifting would snap back down
                self.state = self.STAND
                self.sway_residual = self._crawl_sway(self.phase) if self._crawl else 0.0
            else:
                self.sway_residual = 0.0
                offsets = self._trot_offsets()

        # ---- 4. inverse kinematics --------------------------------------------
        angles, bad = self.kin.solve(self._foot_targets(self.height, offsets))
        self.unreachable_count += len(bad)
        if offsets is not None and p.knee_lead > 0.0:
            # knees: use the pose from `knee_lead` seconds in the future
            ahead = (self.phase + p.knee_lead / self._period) % 1.0
            future, _ = self.kin.solve(self._foot_targets(self.height, self._trot_offsets(ahead)))
            for leg in self.kin.legs.values():
                knee = leg.joint_names[1]
                angles[knee] = future[knee]
        self.last_angles = angles
        return angles

    # ------------------------------------------------------------------ shake hand
    def _support_margin(self, offsets, paw):
        """Static stability with `paw` in the air: how far [m] the centre of mass (all links at their
        real positions) is inside the triangle of the 3 other feet. Negative = outside = it tips over."""
        targets = self._foot_targets(self.height, offsets)
        angles, bad = self.kin.solve(targets)
        if bad:
            return -1.0
        com, _ = self.kin.center_of_mass(angles)
        pts = [targets[n][:2] for n in self.kin.legs if n != paw]
        centroid = np.mean(pts, axis=0)
        margin = math.inf
        for i in range(3):
            a, b = pts[i], pts[(i + 1) % 3]
            e = b - a
            nrm = np.array([-e[1], e[0]]) / np.linalg.norm(e)
            if np.dot(centroid - a, nrm) < 0:
                nrm = -nrm
            margin = min(margin, float(np.dot(com[:2] - a, nrm)))
        return margin

    def _shake_start(self):
        p = self.p
        paw = str(p.shake_leg).strip().lower()
        if paw not in self.kin.legs:
            self.trick_message = f"shake refused: shake_leg '{p.shake_leg}' is not one of {list(self.kin.legs)}"
            return
        zero = {n: np.zeros(3) for n in self.kin.legs}
        up = np.array([p.shake_paw_forward, 0.0, p.shake_paw_up])
        found = None
        for shift in np.arange(0.0, p.shake_max_shift + 1e-9, 0.0025):
            slid = {n: np.array([shift, 0.0, 0.0]) for n in self.kin.legs}   # feet forward = body BACK
            lifted = dict(slid, **{paw: slid[paw] + up})
            margin = self._support_margin(lifted, paw)
            reach = all(not self.kin.solve(self._foot_targets(
                self.height, dict(lifted, **{paw: lifted[paw] + np.array([0.0, 0.0, s * p.shake_amp])})))[1]
                for s in (-1.0, 1.0))
            if margin >= p.shake_margin and reach and not self.kin.solve(self._foot_targets(self.height, slid))[1]:
                found = (shift, margin, slid, lifted)
                break
        if found is None:
            self.trick_message = (f"shake refused: centre of mass can't get {p.shake_margin * 1000:.0f} mm inside the "
                                  f"3-foot triangle with a body slide <= {p.shake_max_shift * 1000:.0f} mm "
                                  "(or the paw pose is out of reach)")
            return
        shift, margin, slid, lifted = found
        n_shakes = max(1.0, round(p.shake_cycles))
        self._shake = {
            "paw": paw, "slid": slid, "i": 0, "t": 0.0, "from": zero, "cur": zero,
            "phases": [("slide", p.shake_shift_time, slid, False),
                       ("lift", p.shake_lift_time, lifted, False),
                       ("shake", n_shakes / max(0.1, p.shake_freq), lifted, True),
                       ("lower", p.shake_lift_time, slid, False),
                       ("slide back", p.shake_shift_time, zero, False)],
        }
        self.state = self.SHAKE
        self.trick_message = (f"shake: body slides back {shift * 1000:.0f} mm -> centre of mass {margin * 1000:.0f} mm "
                              f"inside the 3-foot triangle, then {paw} paw up")

    def _shake_abort(self):
        """T / G / SPACE during the shake: put the paw down (if up) and slide back, from where it is now."""
        s = self._shake
        name = s["phases"][s["i"]][0]
        if name in ("lower", "slide back"):
            return                      # already on the way back
        zero = {n: np.zeros(3) for n in self.kin.legs}
        back = [("slide back", self.p.shake_shift_time, zero, False)]
        if name != "slide":
            back.insert(0, ("lower", self.p.shake_lift_time, s["slid"], False))
        s.update(phases=back, i=0, t=0.0, **{"from": dict(s["cur"])})
        self.trick_message = "shake aborted: paw down, sliding back"

    def _shake_update(self, dt):
        p, s = self.p, self._shake
        name, dur, target, shaking = s["phases"][s["i"]]
        s["t"] += dt
        u = smoothstep(s["t"] / dur)
        cur = {n: s["from"][n] + (target[n] - s["from"][n]) * u for n in self.kin.legs}
        if shaking:                     # whole number of sine periods: starts and ends at 0
            cur[s["paw"]] = target[s["paw"]] + np.array(
                [0.0, 0.0, p.shake_amp * math.sin(2.0 * math.pi * p.shake_freq * s["t"])])
        s["cur"] = cur
        if s["t"] >= dur:
            s["from"], s["i"], s["t"] = {n: v.copy() for n, v in cur.items()}, s["i"] + 1, 0.0
            if s["i"] >= len(s["phases"]):
                self._shake = None
                self.state = self.STAND
                cur = {n: np.zeros(3) for n in self.kin.legs}
        angles, bad = self.kin.solve(self._foot_targets(self.height, cur))
        self.unreachable_count += len(bad)
        return angles

    # ------------------------------------------------------------------ hello gesture
    @property
    def _hello_duration(self):
        p = self.p
        return 2 * p.hello_shift_time + 2 * p.hello_lift_time + max(int(p.hello_waves), 0) * p.hello_wave_period

    def _hello_finish_early(self):
        """Stop the wave now: jump the timeline to 'putting the foot down' (or 'leaning back')."""
        p = self.p
        T, L = p.hello_shift_time, p.hello_lift_time
        W = max(int(p.hello_waves), 0) * p.hello_wave_period
        total, t = 2 * T + 2 * L + W, self._hello_t
        if t < T:
            new = total - t                   # still leaning over: lean back from the same point
        elif t < T + L:
            new = total - T - (t - T)         # still lifting: put it down from the same height
        elif t < T + L + W:
            new = T + L + W                   # waving: start putting the foot down
        else:
            return                            # already on the way back
        if self._last_offsets is not None:
            self._hello_blend = ({n: v.copy() for n, v in self._last_offsets.items()}, 0.0)
        self._hello_t = new

    def _hello_offsets(self, t):
        """Foot offsets for the hello gesture at time t [s] since it started."""
        p = self.p
        T, L = p.hello_shift_time, p.hello_lift_time
        W = max(int(p.hello_waves), 0) * p.hello_wave_period
        total = 2 * T + 2 * L + W
        # lean: 0 -> 1 while shifting over, 1 while the leg is up, 1 -> 0 at the end
        lean = smoothstep(t / T) if t < T else (smoothstep((total - t) / T) if t > total - T else 1.0)
        # lift: 0 -> 1 after leaning, 1 during the waves, 1 -> 0 before leaning back
        if t < T or t > total - T:
            lift = 0.0
        elif t < T + L:
            lift = smoothstep((t - T) / L)
        elif t > T + L + W:
            lift = smoothstep((total - T - t) / L)
        else:
            lift = 1.0
        wave = 0.0
        if T + L <= t <= T + L + W and p.hello_wave_period > 0:
            # up / down around the lifted position; starts and ends at 0 -> no jump
            wave = math.sin(2.0 * math.pi * (t - T - L) / p.hello_wave_period)
        leg = self._hello_leg
        front, left = leg.startswith("f"), leg[1] == "l"
        shift = p.hello_shift_x if front else -p.hello_shift_x    # front waves -> feet forward = body back
        offsets = {}
        for name in self.kin.legs:
            same_side = (name[1] == "l") == left
            dz = (-p.hello_roll if same_side else p.hello_roll)  # waving side longer -> body rolls away
            if name.startswith("f") == front:
                dz -= p.hello_pitch      # only lengthen (shorter rear legs = flatter shins = scraping)
            if name == leg:
                dz = 0.0                 # the waving leg only slides with the others, never gets longer
            offsets[name] = np.array([shift, 0.0, dz]) * lean
        offsets[leg] = offsets[leg] + np.array([p.hello_reach * lift, 0.0,
                                                p.hello_lift * lift + p.hello_wave_amp * wave])
        return offsets

    # ------------------------------------------------------------------ trot maths
    @property
    def _crawl(self):
        return str(self.p.gait_type).strip().lower() == "crawl"

    @property
    def _period(self):
        return self.p.crawl_period if self._crawl else self.p.gait_period

    def _all_feet_down(self, phase):
        """True if the gait clock is in a window where every foot is in stance."""
        if self._crawl:
            u = (phase * 4.0) % 1.0
            return u < 1.0 - self.p.crawl_swing_frac
        beta = self.p.duty_factor
        return all(((phase + off) % 1.0) < beta for off in self.p.phase_offsets.values())

    def _may_stop(self):
        """Crawl: only stop while the body slide is near zero (the rest is faded out afterwards)."""
        return not self._crawl or abs(self._crawl_sway(self.phase)) < 0.25 * self.p.crawl_shift + 1e-9

    # ------------------------------------------------------------------ crawl maths
    def _crawl_legs(self):
        order = [x.strip().lower() for x in str(self.p.crawl_order).split(",") if x.strip()]
        if sorted(order) != sorted(self.kin.legs):
            raise ValueError(f"crawl_order must list each leg once (fl,fr,rl,rr), got '{self.p.crawl_order}'")
        return order

    def _crawl_target(self, slot):
        """Body slide while leg `slot` is lifted, as a shift of ALL feet [m]: front leg up -> feet forward
        (= body back, weight over the rear), rear leg up -> feet back (= body forward)."""
        leg = self._crawl_legs()[slot % 4]
        return self.p.crawl_shift if leg.startswith("f") else -self.p.crawl_shift

    def _crawl_sway(self, phase):
        slot = int((phase % 1.0) * 4.0) % 4
        u = (phase * 4.0) % 1.0
        shift_part = 1.0 - self.p.crawl_swing_frac
        a, b = self._crawl_target(slot - 1), self._crawl_target(slot)
        if u < shift_part:
            return a + (b - a) * smoothstep(u / shift_part)
        return b

    def _crawl_zero_phase(self):
        """A phase in a slide window where the slide is 0 (between a front and a rear target)."""
        shift_part = 1.0 - self.p.crawl_swing_frac
        for slot in range(4):
            a, b = self._crawl_target(slot - 1), self._crawl_target(slot)
            if a * b < 0:
                return (slot + 0.5 * shift_part) / 4.0
        return 0.0

    @property
    def _soft_legs(self):
        return {n.strip().lower() for n in str(self.p.soft_land_legs).split(",") if n.strip()}

    def _soft_swing(self, s, h):
        """Swing of a soft-landing leg at swing progress s (0..1) -> (lift 0..1, forward 0..1).
        Quick lift, forward at full height, then down in two stages: to soft_land_height, then slowly."""
        p = self.p
        up = min(max(p.soft_lift_frac, 0.05), 0.4)
        down = min(max(p.soft_land_frac, 0.1), 0.9 - up)
        if s < up:
            return smoothstep(s / up), 0.0
        if s < 1.0 - down:
            return 1.0, smoothstep((s - up) / (1.0 - up - down))
        u = (s - (1.0 - down)) / down                    # 0..1 through the coming-down part
        zs = min(max(p.soft_land_height / h, 0.0), 0.5) if h > 1e-6 else 0.0   # slow zone as part of h
        k = min(max(p.soft_land_split, 0.1), 0.9)
        if u < 1.0 - k:                                  # fast: full height -> top of the slow zone
            return 1.0 - (1.0 - zs) * smoothstep(u / (1.0 - k)), 1.0
        return zs * (1.0 - smoothstep((u - (1.0 - k)) / k)), 1.0      # slow: the last bit, gently

    def _crawl_offsets(self, phase):
        p = self.p
        vX, vY, wz = self.vel
        legs = self._crawl_legs()
        swing_len = 0.25 * p.crawl_swing_frac             # part of the cycle each foot is in the air
        t_stance = (1.0 - swing_len) * p.crawl_period
        sway = self._crawl_sway(phase)
        offsets = {}
        for k, name in enumerate(legs):
            rx, ry = self.nominal_xy[name] - self.feet_centre
            step = np.array([vX - wz * ry, 0.0]) * t_stance
            length = np.linalg.norm(step)
            if length > p.max_step_length:
                step *= p.max_step_length / length
            step = step * (p.step_scale_left if name[1] == "l" else p.step_scale_right)
            swing_start = (k + 1.0 - p.crawl_swing_frac) / 4.0
            lp = (phase - swing_start) % 1.0
            if lp < swing_len:                            # SWING: up and forward
                s = lp / swing_len
                xy = step * (-0.5 + (s - math.sin(2 * math.pi * s) / (2 * math.pi)))
                h = p.step_height * (p.rear_step_scale if name.startswith("r") else 1.0) * getattr(p, f"lift_scale_{name}", 1.0)
                z = h * 0.5 * (1.0 - math.cos(2 * math.pi * s))
            else:                                         # STANCE: slides back under the body
                s = (lp - swing_len) / (1.0 - swing_len)
                xy = step * (0.5 - s)
                z = 0.0
            offsets[name] = np.array([xy[0] + sway, xy[1], z])
        return offsets

    def _trot_offsets(self, phase=None):
        p = self.p
        phase = self.phase if phase is None else phase
        if self._crawl:
            return self._crawl_offsets(phase)
        lifts = {}
        vX, vY, wz = self.vel
        t_stance = p.duty_factor * p.gait_period
        offsets = {}
        for name, off in p.phase_offsets.items():
            rx, ry = self.nominal_xy[name] - self.feet_centre
            # foot velocity relative to ground = body velocity + turning part (w x r).
            # Only the forward part can be stepped (no hip roll): left/right feet get different
            # step lengths -> the body turns like a tank.
            step = np.array([vX - wz * ry, 0.0 * (vY + wz * rx)]) * t_stance
            length = np.linalg.norm(step)
            if length > p.max_step_length:
                step *= p.max_step_length / length
            step = step * (p.step_scale_left if name[1] == "l" else p.step_scale_right)

            leg_phase = (phase + off) % 1.0
            if leg_phase < p.duty_factor:
                # STANCE: foot on ground, slides backward under the body
                s = leg_phase / p.duty_factor
                xy = step * (0.5 - s)
                z = 0.0
                lift = 0.0
            else:
                s = (leg_phase - p.duty_factor) / (1.0 - p.duty_factor)
                h = p.step_height * (p.rear_step_scale if name.startswith("r") else 1.0) * getattr(p, f"lift_scale_{name}", 1.0)
                f = min(max(p.swing_lift_frac, 0.0), 0.45)
                if name in self._soft_legs:
                    lift, fwd = self._soft_swing(s, h)
                    xy = step * (-0.5 + fwd)
                elif f <= 0.0:
                    # SWING: foot in the air, moves forward on a cycloid curve
                    xy = step * (-0.5 + (s - math.sin(2 * math.pi * s) / (2 * math.pi)))
                    lift = 0.5 * (1.0 - math.cos(2 * math.pi * s))
                else:
                    # SWING, lift-first: straight up, forward at full height, straight down
                    if s < f:
                        lift, fwd = smoothstep(s / f), 0.0
                    elif s > 1.0 - f:
                        lift, fwd = smoothstep((1.0 - s) / f), 1.0
                    else:
                        lift, fwd = 1.0, smoothstep((s - f) / (1.0 - 2.0 * f))
                    xy = step * (-0.5 + fwd)
                z = h * lift
            offsets[name] = np.array([xy[0], xy[1], z])
            lifts[name] = lift
        if p.support_push > 0.0:
            # legs on the ground push down while others are in the air (cancels servo sag)
            amount = p.support_push * max(lifts.values())
            for name in offsets:
                if lifts[name] == 0.0:
                    offsets[name][2] -= amount
        return offsets
