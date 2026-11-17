# QuadPkg — 8-servo linkage-knee quadruped (Isaac Sim + real robot)

One ROS 2 package drives the robot in **Isaac Sim** and on the **real robot** (Jetson + ESP32 + 8 × 160 kg·cm
PWM servos, no feedback) with the same controller code. **Full documentation: [`docs/`](docs/README.md).
New robot? Start with [docs/05](docs/05_real_robot_bringup.md).**

```
 teleop ─/cmd_vel, /quad/mode, /quad/enable─► quad_controller ─/joint_command (fl_hip, fl_knee, …)─┬─► Isaac Sim
                                                                                                    │
                                    hardware_bridge ◄──────────────────────────────────────────────┘
                                      joint → servo (knee linkage!) → pulse µs ──USB──► ESP32 ──8 GPIO PWM──► servos
                                      └─► /joint_states (ESTIMATE), /debug/servo_command
```

Each leg: a **hip** servo (thigh, direct) and a **drive** servo that bends the knee through
crank → coupler → bellcrank (on the hip axis) → conrod. No hip roll: forward/back walking and tank-style
turning, no sideways steps.

## Quick start

```bash
cd ~/quadruped_ws_v03 && colcon build --packages-select QuadPkg && source install/setup.bash
```

| Goal | Command | Docs |
|---|---|---|
| Check the model (mass, COM, servo torque, gait range) | `ros2 run QuadPkg check_robot` | [08](docs/08_urdf_and_linkage.md) |
| Zero the servos (centre, trim, direction) | `ros2 run QuadPkg servo_tool center\|calib\|jog …` | [05](docs/05_real_robot_bringup.md) |
| Run the real robot | `ros2 launch QuadPkg robot.launch.py` | [05](docs/05_real_robot_bringup.md) |
| Run with Isaac Sim | `ros2 launch QuadPkg sim.launch.py` | [06](docs/06_isaac_sim.md) |
| Drive | `ros2 run QuadPkg teleop` (M on, T stand, G crouch, W/X, Q/E, SPACE, K limp) | [03](docs/03_commands.md) |
| See what goes to each servo | `ros2 run QuadPkg servo_monitor` | [07](docs/07_debug_topics.md) |

## Topics

| Topic | Type | Direction |
|---|---|---|
| `/cmd_vel` | geometry_msgs/Twist | teleop → controller (`linear.y` ignored) |
| `/quad/mode` | std_msgs/String (`sit` / `stand`) | teleop → controller |
| `/quad/state` | std_msgs/String | controller → you |
| `/joint_command` | sensor_msgs/JointState | controller → Isaac / bridge |
| `/joint_states` | sensor_msgs/JointState | Isaac (measured) / bridge (**estimate**) → controller |
| `/quad/enable` | std_msgs/Bool | teleop → bridge |
| `/quad/motors_enabled` | std_msgs/Bool | bridge → you |
| `/quad/battery_voltage` | std_msgs/Float32 | bridge → you (only with a voltage divider) |
| `/debug/servo_command` | diagnostic_msgs/DiagnosticArray | bridge → you |
| `/debug/joint_sent` | sensor_msgs/JointState | bridge → you (servo angles, every tick) |

## History

* **Nov 2026, v0.3:** new robot — 8 PWM servos (160 kg·cm), linkage-driven knees, no hip roll, new CAD URDF
  (x forward). Knee-linkage solver, generated sim URDF, ESP32 PWM firmware (protocol v2), open-loop bridge
  with safe start pose, `servo_tool` centre/trim/jog/travel, printable calibration template, new docs.
  The 12-servo ST3215 version is in `legacy/v0.2_st3215/`.
* Oct 2026, v0.2: ST3215 bus servos, 12 DOF (see legacy).
