# 07 · Debug topics and `servo_monitor`

The PWM servos send nothing back. Everything the real robot publishes about the legs is what the
software **sent**, plus what that should produce. A blocked, stalled or slipped leg looks perfect in the
numbers, so watch the robot.

| Topic | Type | Content |
|---|---|---|
| `/joint_command` | JointState | controller → bridge/Isaac: 8 joint angles (rad), `fl_hip, fl_knee, …` |
| `/joint_states` | JointState | real: the bridge's **estimate** (sent servo angles back through the linkage). Isaac: measured |
| `/debug/servo_command` | DiagnosticArray | per servo: controller wish → after limits → servo goal → sent → µs, LIMIT/slew flags |
| `/debug/joint_sent` | JointState | **servo** angles actually sent, every tick (names `fl_hip, fl_drive, …`) — plot it |
| `/quad/state` | String | `STARTUP / SIT / STAND / WALK` |
| `/quad/motors_enabled` | Bool | outputs on? |
| `/quad/battery_voltage` | Float32 | only with a voltage divider wired (see firmware README) |

## `servo_monitor`

```bash
ros2 run QuadPkg servo_monitor
```

```
joint    servo     gpio   ctrl°  servo°    us    est°  flags
fl_hip   fl_hip      13    -8.4    -8.4  1438    -8.4
fl_knee  fl_drive    14   +26.0   +30.1  1723   +26.0  SLEW
```

| Column | Meaning |
|---|---|
| `ctrl°` | joint angle the controller wants (0 = reference/standing pose) |
| `servo°` | servo angle sent. For knees this is the **drive crank** angle: ~1.4 × the knee change, and it also moves when the hip moves |
| `us` | pulse width on the wire |
| `est°` | joint angle that pulse should give (estimate) |
| flags | `LIM` command hit a joint limit · `SLEW` speed-limited this tick · `OFF` motors off |

Bridge log `commands refused (knee linkage would lock up / out of range): {'fl': 12}` means the controller
asked for a knee outside 52…130° (or too close to a loop lock-up), so that leg kept its last good pose.
Usually `stand_height`/`sit_height`/step size are too extreme — run `check_robot`.

Record for later: `ros2 bag record /joint_command /debug/joint_sent /quad/state`.
