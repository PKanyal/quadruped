# 03 · Command cheat sheet

Always first: `cd ~/quadruped_ws_v03 && source install/setup.bash`. Config changes and servo_tool saves go to
`src/QuadPkg/config/` and are used directly: no rebuild needed for config, only for code changes.

## Run

| What | Command |
|---|---|
| Real robot | `ros2 launch QuadPkg robot.launch.py` (`port:=/dev/ttyACM0` to override) |
| Isaac Sim | `ros2 launch QuadPkg sim.launch.py` |
| Drive | `ros2 run QuadPkg teleop` |

Teleop keys: **M** motors on · **K** limp · **T** stand · **G** crouch · **W/X** faster forward/back ·
**Q/E** (or A/D) turn left/right · **SPACE** stop.

## Setup / calibration (robot launch stopped!)

| What | Command |
|---|---|
| ESP32 + pins OK? | `ros2 run QuadPkg servo_tool ping` |
| Check µs per degree (horn only) | `ros2 run QuadPkg servo_tool travel fl_hip 45` |
| **Set zero by typing angles (0–180), then `save`** | `ros2 run QuadPkg servo_tool teach` |
| One servo / all to an absolute angle (90 = middle) | `ros2 run QuadPkg servo_tool set fl_hip 95` / `set all 90` |
| Show the angle every servo holds | `ros2 run QuadPkg servo_tool show` |
| All servos to 1500 µs (mount legs standing) | `ros2 run QuadPkg servo_tool center` |
| Save the held pose as standing zero (with nudge keys) | `ros2 run QuadPkg servo_tool zero` |
| … without keys | `ros2 run QuadPkg servo_tool setzero` |
| Direction of one servo | `ros2 run QuadPkg servo_tool jog fl_drive 10` |
| Servo(s) to an angle RELATIVE to the saved zero | `ros2 run QuadPkg servo_tool angle fl_hip 20` / `angle all 0` |
| Trim from the stored zero | `ros2 run QuadPkg servo_tool calib` |
| Reference (standing) pose | `ros2 run QuadPkg servo_tool ref` |
| Start (parking) pose | `ros2 run QuadPkg servo_tool start` |
| Raw pulse on one servo | `ros2 run QuadPkg servo_tool pulse rr_hip 1550` |
| Limp | `ros2 run QuadPkg servo_tool limp` |


## Check / debug

| What | Command |
|---|---|
| Model: mass, COM, servo torque, gait range | `ros2 run QuadPkg check_robot --stall 15.7 --speed 5.2` |
| Try a payload without editing | `ros2 run QuadPkg check_robot --add lidar 0.17 0.10 0 0.19` |
| Live table: wish → servo → µs | `ros2 run QuadPkg servo_monitor` (`--once` to print one) |
| Publishers, /clock, tracking error (sim) | `ros2 run QuadPkg diagnose` |
| Motors on without teleop | `ros2 topic pub --once /quad/enable std_msgs/msg/Bool "{data: true}"` |
| Crouch / stand without teleop | `ros2 topic pub --once /quad/mode std_msgs/msg/String "{data: stand}"` |

## Models

| What | Command |
|---|---|
| Regenerate the sim URDF after a CAD change | `cd src/QuadPkg && python3 -m QuadPkg.description.sim_urdf` (doc 08) |
| URDF for Isaac (sim robot + payload) | `ros2 run QuadPkg export_urdf ~/quadruped_with_payload.urdf` |
| Re-make the printable template | `cd src/QuadPkg && python3 tools/make_calib_template.py` |
