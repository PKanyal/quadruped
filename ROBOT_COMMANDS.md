# Real robot commands (cheat-sheet; full guide in README.md)

Every new terminal on the Orin already loads ROS + this workspace (`~/.bashrc`). Check with
`ros2 pkg prefix QuadPkg` -> must print `~/quadruped/install/QuadPkg`.

Only ONE robot launch at a time (one program can own the ESP32 on /dev/ttyUSB0).
Never run `mujoco.launch.py` on the same ROS network while the robot runs -- give the sim its own:
`ROS_DOMAIN_ID=42 ros2 launch QuadPkg mujoco.launch.py ...` (and teleop for it with `ROS_DOMAIN_ID=42`).

## Terminal 1 -- start the robot (pick ONE gait)

| command | gait |
|---|---|
| `ros2 launch QuadPkg robot.launch.py` | team gait (quad_params.yaml), max 0.055 m/s |
| `ros2 launch QuadPkg robot.launch.py gait:=steady` | straight + steady, 20 mm steps, max 0.08 -- **start here** |
| `ros2 launch QuadPkg robot.launch.py gait:=highstep` | steady, 40 mm steps, max 0.08 |
| `ros2 launch QuadPkg robot.launch.py gait:=highstep50` | steady, 50 mm steps, max 0.08 |
| `ros2 launch QuadPkg robot.launch.py gait:=test` | first 0.08 gait (1.0 s cycle, 25 mm steps) |
| `ros2 launch QuadPkg robot.launch.py gait:=fast` | 50 mm steps, max 0.10 -- ABOVE the team's 0.08 limit, robot supported only |

Other ESP32 port: add `port:=/dev/ttyACM0`.
The Xbox gamepad starts with every robot launch (dongle in, pad on -> `/dev/input/js0`). No pad wanted: add `joy:=false`.

## Gamepad (from quadruped_v05, config/joystick.yaml)

| button | action |
|---|---|
| START | motors ON (robot parked in the SIT pose first) |
| A | stand |
| hold **LB** + left stick | up/down = walk forward/back, left/right = turn (let go of LB = stop) |
| D-pad up / down | speed 100 / 75 / 50 / 25 % |
| click RIGHT stick | shake hand (front-left paw, same as keyboard H) |
| X / Y | hello wave with the front-LEFT / front-RIGHT leg |
| RB | stop (also ends a shake / hello early, paw goes down) |
| B | sit |
| BACK or XBOX | motors OFF = limp -- HOLD the robot first |

Full stick = 0.055 m/s (`scale_linear` in joystick.yaml; the controller also caps it at the gait's max_vx).
Wrong buttons on your pad: `ros2 topic echo /joy`, press it, edit `button_commands` in joystick.yaml.

## Terminal 2 -- drive with the keyboard (works together with the gamepad)

```
ros2 run QuadPkg teleop --ros-args -p lin_step:=0.04      # W = 0.04, WW = 0.08 m/s
ros2 run QuadPkg teleop --ros-args -p lin_step:=0.05      # for gait:=fast (W = 0.05, WW = 0.10)
```

| key | action |
|---|---|
| (before M) | park the robot in the SIT pose (crouch) -- the servos jump to it |
| **M** | motors ON |
| **T** | stand up |
| **W / X** | faster forward / backward (each press = lin_step) |
| **Q / E** (A / D) | turn left / right |
| **SPACE** | stop walking (also ends a shake / hello early) |
| **H** | shake hand (only from standing still: lean back 55 mm, front-LEFT paw up 100 mm, 3 shakes, ~8 s) |
| **J / U** | hello wave with the front-LEFT / front-RIGHT leg (body leans away, 3 slow waves, ~13 s) |
| **G** | sit |
| **K** | motors OFF = limp -- HOLD the robot first |
| Ctrl-C | quit teleop (robot keeps holding its pose) |

Trouble: **SPACE**, then **G**. During the shake, **T** or **G** puts the paw down first.

## Order for a first test
1. Robot supported / held. Terminal 1 with `gait:=steady`. Terminal 2 teleop.
2. Robot in SIT pose -> **M** -> **T**.
3. Legs in the air: **W** once (0.04), watch the legs, **SPACE**.
4. On the floor: **W** (0.04) ~10 s, then **W** again (0.08) ~10 s. Feel the servos (hot = stop).
5. **H** (shake) and **J** / **U** (hello) with a hand near the robot (first time: hold it loosely).
6. **G** to sit, **K** only while holding it, Ctrl-C.

## Tuning (edit the yaml, Ctrl-C the launch, start it again -- no rebuild)
Files: `~/quadruped/src/QuadPkg/config/quad_params_<gait>_gait.yaml`
- curves LEFT -> `step_scale_left: 1.05` (1.10 ...); curves RIGHT -> `step_scale_right: 1.05`
- toes scrape -> higher `step_height`
- hello tips toward the waving leg -> `hello_shift_x: 0.06` / `hello_roll: 0.02`
- one foot drags -> `lift_scale_fl` / `_fr` / `_rl` / `_rr: 1.3` (per-leg step height)
- shake tips forward/right -> add `shake_margin: 0.035` (leans back further);
  paw height `shake_paw_up` (default 0.10, leg reaches ~0.11), shake size `shake_amp`, number `shake_cycles`,
  right paw instead `shake_leg: "fr"`

## Metal servo discs (both RIGHT legs) -- soft landing
`quad_params.yaml`: `soft_land_legs: "fr,rr"` -> the right feet come down slowly over the last 12 mm
(touchdown ~0.06-0.09 m/s instead of ~0.15-0.20). Same height, same stride, left legs unchanged.
- still hitting hard -> `soft_land_height: 0.015` (longer slow zone) or `soft_land_split: 0.7`
- feet scuff at the end of the swing -> `soft_land_height: 0.008`
- off: `soft_land_legs: ""`;  metal on all four: `soft_land_legs: "fl,fr,rl,rr"`

## Watching / debugging (extra terminal)
```
ros2 topic echo /quad/state            # STAND / WALK / SHAKE / HELLO / SIT
ros2 topic echo /joy                   # gamepad buttons / sticks arriving?
ros2 run QuadPkg servo_monitor         # wanted angle -> servo angle -> pulse
ros2 run QuadPkg diagnose              # publishers, clock, tracking
ros2 topic echo /quad/motors_enabled
```
