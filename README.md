# Quadruped (QuadPkg)

ROS 2 (Humble) package for an 8-servo quadruped with linkage knees, driven from a Jetson Orin.

```
Jetson Orin (ROS 2)  ==USB 921600 baud==>  ESP32 (firmware/esp32_pwm_bridge)  ==8 GPIO PWM==>  8 hobby servos
   controller + hardware_bridge + teleop
```

- **2 servos per leg**: `hip` swings the thigh, `drive` bends the knee through a linkage.
- Servos are **open loop**: no position feedback. The robot assumes where the legs start, so you
  **must park it in the sit/crouch pose before switching the motors on**.
- The same controller and config run the real robot and a **MuJoCo simulation**.

---

## Contents

1. [Repository layout](#repository-layout)
2. [One-time setup on a new Orin](#one-time-setup-on-a-new-orin)
3. [Flash the ESP32](#flash-the-esp32)
4. [Calibrate the servos](#calibrate-the-servos)
5. [Run the robot](#run-the-robot)
6. [Controls: gamepad and keyboard](#controls)
7. [Simulation (MuJoCo)](#simulation-mujoco)
8. [Tuning](#tuning)
9. [Debugging and troubleshooting](#debugging-and-troubleshooting)

---

## Repository layout

```
quadruped/                         <- this is a colcon workspace
├── ROBOT_COMMANDS.md              quick command cheat-sheet
└── src/QuadPkg/
    ├── QuadPkg/
    │   ├── gait/                  controller node (trot gait, stand / sit / shake / hello)
    │   ├── hardware/              hardware_bridge (Jetson -> ESP32), servo_tool, serial protocol
    │   ├── kinematics/            leg IK + knee linkage
    │   ├── teleop/                keyboard and Xbox gamepad teleop
    │   ├── sim/                   MuJoCo simulator node
    │   ├── description/           URDF / payload helpers
    │   └── debug/                 diagnose, servo_monitor, check_robot
    ├── config/
    │   ├── hardware.yaml          serial port, GPIO pins, servo calibration (REAL robot)
    │   ├── quad_params.yaml       gait / body parameters (base)
    │   ├── quad_params_<name>_gait.yaml   gait profiles, picked with gait:=<name>
    │   ├── joystick.yaml          gamepad button mapping
    │   └── payload.yaml           extra mass on the body
    ├── launch/
    │   ├── robot.launch.py        REAL robot
    │   └── mujoco.launch.py       simulation
    ├── firmware/esp32_pwm_bridge/ ESP32 Arduino firmware
    ├── urdf/                      CAD and sim URDFs + meshes
    └── tools/mujoco_remote_view.py   view the Orin's sim on a laptop
```

> Config files are read from `src/QuadPkg/config/` directly, so after editing a yaml you only
> restart the launch. **No rebuild needed** for config changes. Python code changes do need a rebuild.

---

## One-time setup on a new Orin

### 1. ROS 2 Humble and dependencies

Install ROS 2 Humble (JetPack / Ubuntu 22.04) following the official guide, then:

```bash
sudo apt install ros-humble-joy python3-serial python3-numpy python3-yaml python3-colcon-common-extensions
pip3 install mujoco            # only needed for the simulation
```

### 2. Serial port permission

```bash
sudo usermod -aG dialout $USER      # then log out and back in (or reboot)
```

Without this you get `Permission denied: '/dev/ttyUSB0'`.

### 3. USB-serial driver for the ESP32 (CH340 chip)

The ESP32 board uses a **CH340** USB chip (`1a86`). The stock Jetson kernel may not ship the
`ch341` driver. Plug the ESP32 in and check:

```bash
ls -l /dev/serial/by-id/            # expect: usb-1a86_USB_Serial-if00-port0 -> ../../ttyUSB0
```

If nothing appears, build the `ch341` kernel module for your kernel (`uname -r`) from the
Linux source `drivers/usb/serial/ch341.c`, then install it:

```bash
# in a folder containing ch341.c and a Makefile with:  obj-m += ch341.o
make -C /lib/modules/$(uname -r)/build M=$PWD modules
sudo mkdir -p /lib/modules/$(uname -r)/extra
sudo cp ch341.ko /lib/modules/$(uname -r)/extra/
sudo depmod -a && sudo modprobe ch341
```

### 4. Get the code and build

```bash
cd ~
git clone git@github.com:PKanyal/quadruped.git
cd ~/quadruped
colcon build --symlink-install
echo "source /opt/ros/humble/setup.bash"        >> ~/.bashrc
echo "source ~/quadruped/install/setup.bash"    >> ~/.bashrc
source ~/.bashrc
ros2 pkg prefix QuadPkg                          # should print ~/quadruped/install/QuadPkg
```

### 5. Gamepad (optional)

Plug in the Xbox wireless dongle and switch the pad on. `ls /dev/input/js*` should show `/dev/input/js0`.

---

## Flash the ESP32

Firmware: `src/QuadPkg/firmware/esp32_pwm_bridge/` (classic ESP32 dev board, Arduino-ESP32 core 2.x or 3.x,
no extra libraries). The GPIO pin list is **not** in the firmware. The Orin sends it from
`config/hardware.yaml` at start-up, so rewiring only needs a yaml edit.

**Arduino IDE 2:** add the board URL
`https://espressif.github.io/arduino-esp32/package_esp32_index.json`, install **esp32 by Espressif**,
open `esp32_pwm_bridge.ino`, choose **ESP32 Dev Module** and the port, then **Upload**
(hold **BOOT** if it hangs at `Connecting...`).

**Or from the Orin with `arduino-cli`:**

```bash
arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index && arduino-cli core install esp32:esp32
cd ~/quadruped/src/QuadPkg/firmware/esp32_pwm_bridge
arduino-cli compile --fqbn esp32:esp32:esp32 . && arduino-cli upload --fqbn esp32:esp32:esp32 -p /dev/ttyUSB0 .
```

**Check:**

```bash
ros2 run QuadPkg servo_tool ping
# expected: "ESP32 firmware v1, protocol v2" and "pins accepted: fl_hip=GPIO13, ..."
```

---

## Calibrate the servos

Needed on a new robot, after re-mounting a servo horn, or after swapping a servo.
**The robot launch must be stopped**, since only one program can own the serial port.

Servo order everywhere: `fl_hip fl_drive fr_hip fr_drive rl_hip rl_drive rr_hip rr_drive`
(fl = front-left, rr = rear-right).

```bash
ros2 run QuadPkg servo_tool ping        # ESP32 there, pins OK?
ros2 run QuadPkg servo_tool teach       # easiest: interactive calibration
```

In `teach`, type absolute angles such as `fl_hip 95` or `all 90` (0..180, 90 = middle) until the robot
stands correctly: **thigh ~48° back, knee ~96°, each foot under its hip axis**. Then type `save`.
That pose becomes the zero, and `offset_us` plus `calibrated: true` are written into
`src/QuadPkg/config/hardware.yaml`.

Other useful commands:

| command | does |
|---|---|
| `servo_tool center` | hold all servos at 1500 µs, used while mounting horns |
| `servo_tool jog SERVO DEG` | move one servo and confirm its direction (flips `direction` if wrong) |
| `servo_tool ref` | glide to the standing pose |
| `servo_tool start` | glide to the start (crouch) pose |
| `servo_tool show` | print what every servo is holding |
| `servo_tool limp` | all servos off. **Support the robot first.** |

---

## Run the robot

> **Safety first**
> - Hold or support the robot for the first runs (legs in the air).
> - Run **one** robot launch at a time.
> - Park the robot in the **sit / crouch pose before motors ON**. The servos jump to that pose.
> - Motors OFF (`K` / BACK) makes the robot go limp. **Hold it first.**
> - Feel the servos after walking. If they are hot, stop.

### Terminal 1: start the robot (pick one gait)

```bash
ros2 launch QuadPkg robot.launch.py gait:=steady       # recommended start
```

| gait | description |
|---|---|
| *(none)* | base gait (`quad_params.yaml`), max 0.055 m/s |
| `gait:=steady` | straight and steady, 20 mm steps, max 0.08 m/s. **Start here.** |
| `gait:=highstep` | 40 mm steps, max 0.08 m/s |
| `gait:=highstep50` | 50 mm steps, max 0.08 m/s |
| `gait:=test` | 1.0 s cycle, 25 mm steps |
| `gait:=fast` | 50 mm steps, max 0.10 m/s. Run it supported only. |

Launch options: `joy:=false` (no gamepad), `port:=/dev/ttyACM0` (other serial port),
`payload_file:=/path/to/payload.yaml`.

### Terminal 2: keyboard teleop (optional, works alongside the gamepad)

```bash
ros2 run QuadPkg teleop --ros-args -p lin_step:=0.04    # W = 0.04, WW = 0.08 m/s
```

### First test, step by step

1. Robot supported. Terminal 1 `gait:=steady`, Terminal 2 teleop.
2. Robot in the **sit pose** -> **M** (motors on) -> **T** (stand).
3. Legs in the air: **W** once, watch the legs, **SPACE** to stop.
4. On the floor: **W** for about 10 s, then **W** again (0.08 m/s) for about 10 s. Check servo temperature.
5. Try **H** (shake hand) and **J** / **U** (hello wave) with a hand near the robot.
6. **G** to sit, **K** (motors off) only while holding it, then Ctrl-C.

If anything goes wrong: **SPACE**, then **G**.

---

## Controls

### Xbox gamepad (`config/joystick.yaml`)

| button | action |
|---|---|
| START | motors ON (robot parked in the sit pose first) |
| A | stand |
| hold **LB** + left stick | up/down = walk forward/back, left/right = turn (release LB = stop) |
| D-pad up / down | speed 100 / 75 / 50 / 25 % |
| click RIGHT stick | shake hand (front-left paw) |
| X / Y | hello wave with front-LEFT / front-RIGHT leg |
| RB | stop (also ends shake / hello early) |
| B | sit |
| BACK or XBOX | motors OFF, robot goes limp. **Hold it.** |

If a button does the wrong thing, run `ros2 topic echo /joy`, press the button, and fix
`button_commands` in `joystick.yaml`.

### Keyboard (`ros2 run QuadPkg teleop`)

| key | action |
|---|---|
| **M** | motors ON |
| **T** | stand up |
| **W / X** | faster forward / backward (each press = `lin_step`) |
| **Q / E** (or A / D) | turn left / right |
| **SPACE** | stop walking |
| **H** | shake hand (from standing still) |
| **J / U** | hello wave, front-LEFT / front-RIGHT leg |
| **G** | sit |
| **K** | motors OFF, robot goes limp. **Hold it.** |
| Ctrl-C | quit teleop (robot keeps its pose) |

---

## Simulation (MuJoCo)

Same controller, same config. What you tune in the sim is what the robot runs.
**Do not run it on the same ROS network as the real robot.** Use a separate domain:

```bash
ROS_DOMAIN_ID=42 ros2 launch QuadPkg mujoco.launch.py                 # opens the viewer
ROS_DOMAIN_ID=42 ros2 launch QuadPkg mujoco.launch.py gait:=steady    # preview a gait
ROS_DOMAIN_ID=42 ros2 run QuadPkg teleop                              # T stand, W walk (no M needed)
```

Running headless on the Orin and viewing on a laptop (no ROS needed on the laptop):

```bash
# Orin
ROS_DOMAIN_ID=42 ros2 launch QuadPkg mujoco.launch.py headless:=true
# Laptop
pip install mujoco numpy
python src/QuadPkg/tools/mujoco_remote_view.py <orin-ip>      # macOS: mjpython ...
```

---

## Tuning

Edit the yaml, Ctrl-C the launch, start it again. No rebuild needed.
Gait files: `src/QuadPkg/config/quad_params.yaml` and `quad_params_<gait>_gait.yaml`.

| symptom | parameter |
|---|---|
| curves left / right | `step_scale_left: 1.05` / `step_scale_right: 1.05` |
| toes scrape | raise `step_height` |
| one foot drags | `lift_scale_fl` / `_fr` / `_rl` / `_rr: 1.3` |
| hello tips toward the waving leg | `hello_shift_x: 0.06`, `hello_roll: 0.02` |
| shake tips forward / right | `shake_margin: 0.035`; paw height `shake_paw_up`; right paw `shake_leg: "fr"` |
| hard foot landings (metal servo discs) | `soft_land_legs: "fr,rr"`, `soft_land_height`, `soft_land_split` |

Wiring changes (GPIO pins) and the serial port are in `config/hardware.yaml`.

---

## Debugging and troubleshooting

```bash
ros2 topic echo /quad/state            # STAND / WALK / SHAKE / HELLO / SIT
ros2 topic echo /quad/motors_enabled
ros2 topic echo /joy                   # are gamepad inputs arriving?
ros2 run QuadPkg servo_monitor         # wanted angle -> servo angle -> pulse
ros2 run QuadPkg diagnose              # publishers, clock, tracking
ros2 run QuadPkg check_robot           # mass / COM / servo torque check (no ROS)
```

| problem | fix |
|---|---|
| `Permission denied: '/dev/ttyUSB0'` | `sudo usermod -aG dialout $USER`, then log out and back in |
| no `/dev/ttyUSB0` / nothing in `/dev/serial/by-id/` | CH340 driver missing, see [setup step 3](#3-usb-serial-driver-for-the-esp32-ch340-chip); try another cable (some are charge-only) |
| `No answer from the ESP32` | wrong port (`port:=...`), firmware not flashed, or another program (servo_tool, Serial Monitor) has the port open |
| `firmware speaks protocol v1` | old firmware on the board. Flash `esp32_pwm_bridge`. |
| `ros2 pkg prefix QuadPkg` points at another workspace | fix the `source .../install/setup.bash` line in `~/.bashrc` |
| legs jump violently at motors ON | robot was not parked in the sit pose. Park it first. |
| one leg moves the wrong way | `servo_tool jog SERVO 10` and let it flip `direction` |
| gamepad does nothing | `ls /dev/input/js0`; you must **hold LB** to walk; launch without `joy:=false` |
