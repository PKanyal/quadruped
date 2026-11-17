# 05 · Real robot bring-up — 8 PWM servos, no feedback

Do this once, top to bottom. Every command works the same on the Jetson or on your laptop with the
ESP32 plugged into it. **Stop `robot.launch.py` while you use `servo_tool`** — only one program can
own the serial port.

What's different from the old ST3215 robot, and why this guide is longer:

| Old (v0.2, ST3215 bus servos) | Now (v0.3, 160 kg·cm PWM servos) |
|---|---|
| 12 servos, hip roll + thigh + knee | **8 servos**: hip + drive per leg, no hip roll |
| knee servo turned the knee directly | **drive** servo turns the knee through crank → coupler → bellcrank → conrod |
| servos reported their position | servos report **nothing**: the software only knows what it *sent* |
| zero = "middle" button in the web app, stored in the servo | zero = **horn mounted at 1500 µs** + **software trim `offset_us`** |
| torque off = limp, real pose still known | outputs off = limp, **pose unknown** until you park the robot |

The **reference pose** is the zero of everything (controller, Isaac, servo centre):

```
thigh 48° back from vertical, knee bent 96°, foot ball centre EXACTLY below the hip axis,
200.7 mm from it (foot bottom 211.7 mm below the axis). Identical for all 4 legs.
```

Print **`docs/calibration_template.pdf` at 100 %** now (check the 100 mm bars with a ruler). Page 1 is
for the right legs, page 2 for the left legs.

---

## 0. Check the model (no hardware)

```bash
ros2 run QuadPkg check_robot --stall 15.7 --speed 5.2
```
> **Breakdown**
> - Checks mass, centre of mass, the torque each servo needs **through the linkage**, and the servo range and speed the gait needs.
> - `--stall`: your servo's stall torque in Nm at your supply voltage (160 kg·cm ≈ 15.7 Nm). Use the datasheet value.
> - `--speed`: no-load speed in rad/s (0.20 s/60° = 5.2 rad/s). Datasheet again.

Expect `RESULT: 0 error(s)`. Weigh the real robot and fix `config/payload.yaml` if it's far from ~10.4 kg.

## 1. Wiring and power

```
                 USB (data + ESP32 power)
 Jetson/laptop ─────────────────────────── ESP32
                                            │ GPIO a..h  (8 signal wires)
                                            │ GND ─────────────┐
 Battery ── fuse ── switch ── servo power bus (V+ / GND) ───────┴── 8 servos (V+, GND, signal)
```

1. **Servo power never comes from the ESP32 or USB.** Each 160 kg·cm servo can pull several amps at
   stall. Use a supply/BEC rated for the servos' voltage and for the total current (datasheet: stall
   current × 8 is the worst case; walking needs much less), thick wires and a fuse.
2. **Common ground:** connect the servo-supply GND to an ESP32 GND pin. Without it the servos jitter or
   do nothing.
3. A big capacitor (e.g. 1000–2200 µF, rated above the servo voltage) across the servo bus near the
   servos smooths current spikes.
4. Signal wires: one GPIO per servo. The ESP32 outputs 3.3 V pulses — most servos accept that. If a servo
   twitches or ignores the signal, add a 3.3 → 5 V level shifter (e.g. 74AHCT125).
5. Write **your** pins into `config/hardware.yaml` (already filled in with yours: 25, 26, 32, 33, 16, 17, 18, 19), in this exact order:

```yaml
    gpio_pin: [25, 26, 32, 33, 16, 17, 18, 19]
    #          fl_hip fl_drive fr_hip fr_drive rl_hip rl_drive rr_hip rr_drive
```

| Allowed GPIOs | Avoid |
|---|---|
| 4, 13, 14, 16–19, 21–23, 25–27, 32, 33 | 0, 2, 5, 12, 15 (boot pins, may twitch at reset — allowed with a warning) |
| | 6–11 (flash), 34–39 (input only), 1/3 (the USB link) — **refused** |

`fl` = front-left, `rr` = rear-right. `hip` = the servo whose disc is the thigh. `drive` = the servo with
the crank (the 18-tooth horn + metal plate) that drives the coupler.

## 2. Flash the ESP32

Follow [`firmware/README.md`](../firmware/README.md) (Arduino IDE, ~5 minutes). Then:

```bash
cd ~/quadruped_ws_v03 && colcon build --packages-select QuadPkg && source install/setup.bash
ros2 run QuadPkg servo_tool ping
```
> **Breakdown**
> - `ping`: says hello to the firmware, sends your pin list, prints `pins accepted: fl_hip=GPIO13, ...`.
> - A refused pin is named in the error (wrong number, flash pin, duplicate).

## 3. Know your servo: 180° or 270°? (horns OFF)

`us_per_deg` in `hardware.yaml` turns degrees into microseconds. 500–2500 µs is 270° on most "270°"
servos (**7.407**) and 180° on "180°" servos (**11.111**, the setting now in the config). Check one servo with only a horn on it:

```bash
ros2 run QuadPkg servo_tool travel fl_hip 45
```
> **Breakdown**
> - Puts `fl_hip` at the centre (1500 µs), then +45° and −45° as `us_per_deg` predicts, waiting for ENTER each time.
> - Hold a protractor on the horn. If it turned X° instead of 45°, the tool prints the corrected `us_per_deg`.
> - Do this with **no leg attached**. A wrong `us_per_deg` on an assembled leg can drive the linkage into its end stop.

## 4. Set the standing zero

Config edits and `servo_tool` saves go straight into `src/QuadPkg/config/hardware.yaml`, which the tools
and `robot.launch.py` read directly. **No rebuild needed.** Robot **on a box, feet free**.

### Easiest: `teach` (type angles, then save)

```bash
ros2 run QuadPkg servo_tool teach
```
```
teach> all 90            every servo to 90 deg = the middle of its 0..180 range (first move: servos JUMP)
teach> fl_hip 95         one servo to an ABSOLUTE angle 0..180 (glides there)
teach> 2 80              same, by number: 1 fl_hip 2 fl_drive 3 fr_hip 4 fr_drive 5 rl_hip 6 rl_drive 7 rr_hip 8 rr_drive
teach> show              current angle of all 8
teach> save              -> asks y/n, then this pose = the STANDING ZERO (offset_us + calibrated: true)
teach> quit              servos keep holding (servo_tool limp releases)
```
> **Breakdown**
> - Angles are the servo's own 0…180° scale (90° = 1500 µs). Calibration and direction are NOT applied here.
> - Mount the legs at `all 90` (nearest spline tooth), then nudge each servo by angle until the robot is in the
>   standing pose, then `save`.
> - After saving, every other command (`ref`, `angle`, teleop, the robot launch) treats that pose as 0.

**The pose you save must be the standing pose:** thigh 48° back from vertical, knee bent 96°, foot ball
centre straight under the hip axis and 200.7 mm below it. The walking maths assume the robot's geometry in
exactly that pose. The template (`docs/calibration_template.pdf`, print at 100 %) shows it 1:1.

### Same thing, other ways

| Command | What it does |
|---|---|
| `servo_tool center` | every servo to 1500 µs (= 90°) and hold — for mounting the legs |
| `servo_tool set fl_hip 95` | one servo to an absolute angle and hold (`set all 90` for all) |
| `servo_tool show` | print what every servo holds now |
| `servo_tool setzero` | save what is held RIGHT NOW as the standing zero |
| `servo_tool zero` | nudge with keys (`1`–`8`, `+`/`-` = 1 µs, `]`/`[` = 10 µs), `s` saves |

## 5. Direction of every servo

```bash
ros2 run QuadPkg servo_tool jog fl_hip 10
```
> Moves ONE servo +10° from the zero and back, and prints what you should see. Answer `n` if it went the other
> way: its `direction` gets flipped in the config. Do all 8: `fl_hip fl_drive fr_hip fr_drive rl_hip rl_drive rr_hip rr_drive`.

| Servo | Positive means (same on all 4 legs) |
|---|---|
| `_hip` | the whole leg swings **forward** (toward the nose) |
| `_drive` | the knee **bends more**: the foot comes up toward the body |

Flipping a direction doesn't change the zero.

## 6. Moving servos by hand (any time)

```bash
ros2 run QuadPkg servo_tool angle fl_hip 20     # one servo: 20° from the standing zero, + = forward / bend
ros2 run QuadPkg servo_tool angle all 0         # every servo back to the standing zero
ros2 run QuadPkg servo_tool pulse fl_hip 1600   # raw pulse width, no calibration applied
ros2 run QuadPkg servo_tool limp                # release
```
Keep the drive servos within about ±40°: the knee linkage locks up beyond that (the robot launch
refuses such poses, `angle` does not).

## 7. Check the two poses that matter

```bash
ros2 run QuadPkg servo_tool ref
```
> **Breakdown**
> - Glides to the reference (standing) pose and holds. All 4 legs should match the template and look identical.

```bash
ros2 run QuadPkg servo_tool start
```
> **Breakdown**
> - Glides to `start_pose` (default `sit` = the crouch: thigh ~56° back, knee ~122°, dashed on the template).
> - **This is the parking pose.** The bridge assumes the legs are here when you press M (see step 8).

Optional floor test: set it down on the floor in `ref` (supported). The body should be level, at the same
height at all 4 hips (hip axis 211.7 mm above the floor), with no foot sliding.

## 8. First stand with ROS

Why parking matters: with no feedback, the bridge can't know where the legs are at power-up. It
**assumes `start_pose`**. When you enable, every servo jumps at full speed to that pose, then glides to
the controller's pose at `enable_velocity` (0.5 rad/s). If the legs are already roughly in the crouch,
the jump is small.

Terminal 1:
```bash
ros2 launch QuadPkg robot.launch.py
```
> **Breakdown**
> - Starts `hardware_bridge` (ESP32) and `quad_controller`. Outputs stay OFF.
> - Read the first lines: `ESP32 firmware v1 (protocol v2)`, `pins: fl_hip=GPIO..`, `Loaded … total mass 10.4 kg`.
>   `calibrated: false` → you haven't saved a zero yet (step 4, `servo_tool teach` → `save`).

Terminal 2:
```bash
ros2 run QuadPkg servo_monitor
```
> **Breakdown**
> - Live table per joint: controller wish → servo angle → pulse µs. `est°` is what the pulse **should** give, not a measurement.

Terminal 3:
```bash
ros2 run QuadPkg teleop
```

1. Robot **on the box**, legs hand-placed roughly in the crouch (template, dashed). Press **M**: small
   jump, then the legs settle in the crouch.
2. Press **T**: the legs glide to standing, in the air. **G** brings them back to the crouch.
3. To get onto the floor: with the legs in the crouch (**G**), lift the robot off the box with both hands
   and set it down on its feet. Press **T**: it stands up.
4. **K** = limp at any time. The robot drops. Re-park it in the crouch before the next **M**.

## 9. First steps

Feet on the floor, standing: press **W** once (0.02 m/s), then again. Diagonal pairs (fl+rr, fr+rl) swing
together. **Q/E** turn in place (tank style: left and right feet step in opposite directions, with a
little sideways slip). There is **no sideways walking**: this robot has no hip roll, so A/D also turn.
**SPACE** stops. If something's off, see [09 · Troubleshooting](09_troubleshooting.md).

## Everyday routine

| Start | Stop |
|---|---|
| 1. USB to ESP32 (servos still unpowered) | 1. **SPACE**, then **G** (crouch) |
| 2. Servo power on (no pulses yet → limp) | 2. Hold the robot, **K** (limp) |
| 3. Park the robot in the crouch (box or floor) | 3. Servo power off |
| 4. `ros2 launch QuadPkg robot.launch.py`, teleop, **M**, **T** | 4. Ctrl-C the launch |

## Safety without feedback

- **Nothing detects a stall.** If a leg is blocked, the servo pushes at full current until it overheats.
  The fuse is your current limit; touch-check servo temperature after the first walks.
- Never drive a leg into a hard stop or the body by hand-editing poses. The bridge refuses any command
  that would push the knee linkage near lock-up (knee outside 52…130°) and logs `commands refused`.
- The ESP32 watchdog holds the last pulses if USB goes silent for 0.5 s (`watchdog_outputs_off: true`
  = go limp instead).
- Some digital servos **keep holding** when pulses stop. Test with `servo_tool limp`. If yours hold,
  "K" isn't an emergency stop: put a switch in the servo power line.

## Torque reality check

`check_robot` says (10.4 kg, one foot carrying 60 % in trot): about **5.5 Nm on each hip servo and 5.6 Nm
on each drive servo**, i.e. ~36 % of a 15.7 Nm stall. The hip servo carries load even with the foot under
the hip, because it reacts the knee linkage's force. The drive servo turns ~1.4° per knee degree, so it
needs less torque than the knee itself. Lower supply voltage means less stall torque. Rerun `check_robot`
with your datasheet value.
