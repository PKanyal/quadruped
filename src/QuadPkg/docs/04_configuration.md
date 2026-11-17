# 04 · Configuration reference

All three files live in `src/QuadPkg/config/`. The launch files and `servo_tool` read them **from src/
directly**, so edits take effect at the next launch without rebuilding.
ROS 2 is strict about types: write `0.0`, not `0`, for decimals; whole numbers without `.0`.

## `hardware.yaml` — real robot only (`hardware_bridge`, `servo_tool`)

Every list has 8 entries in this order: `fl_hip, fl_drive, fr_hip, fr_drive, rl_hip, rl_drive, rr_hip, rr_drive`.

```
pulse_us = center_us + offset_us + direction * servo_angle_deg * us_per_deg
```

| Key | Default | Meaning |
|---|---|---|
| `port`, `baud` | `/dev/ttyUSB0`, 921600 | ESP32 USB port; baud must match the firmware |
| `gpio_pin` | 25, 26, 32, 33, 16, 17, 18, 19 | your ESP32 pin per servo |
| `pwm_hz` | 50 | servo frame rate |
| `center_us` | 1500.0 | pulse of the servo's middle; horns are mounted here |
| `us_per_deg` | 11.111 | 180° servo (500–2500 µs). A 270° servo would be 7.407. Check with `servo_tool travel` |
| `pulse_min_us`, `pulse_max_us` | 500, 2500 | never sent outside this (also enforced by the firmware) |
| `direction` | all 1.0 | `servo_tool jog --write` flips them |
| `offset_us` | all 0 | standing-zero trim, written by `servo_tool zero` / `setzero` / `calib` |
| `calibrated` | false | motors refuse to enable while false |
| `start_pose` | `"sit"` | where the bridge **assumes** the legs are at power-up/after limp: `sit`, `stand` or `[hip_deg, knee_deg]` |
| `max_velocity` | 4.0 | rad/s slew limit per servo (gait needs ≤ 3) |
| `enable_velocity`, `enable_ramp_time` | 0.5, 5.0 | slow glide for the first seconds after M |
| `watchdog_ms`, `watchdog_outputs_off` | 500, false | ESP32: USB silent → hold pulses (false) or limp (true) |
| `outputs_off_on_exit` | false | Ctrl-C on the launch: keep holding (false) or limp |
| `min_voltage` | 0.0 | low-battery warning (needs a divider on `VSENSE_PIN`, see firmware) |
| `debug_topics`, `debug_rate_hz` | true, 10.0 | `/debug/servo_command`, `/debug/joint_sent` |

## `quad_params.yaml` — controller (sim + real)

| Key | Default | Meaning |
|---|---|---|
| `stand_height` | 0.1407 | base_link origin above the foot centres. 0.1407 = reference pose = servos at centre |
| `sit_height` | 0.085 | crouch (knee ~122°). Lowest possible ~0.075 (knee linkage limit 130°) |
| `start_mode` | `sit` | pose after startup. `sim.launch.py` overrides it to `stand` |
| `height_transition_time`, `startup_time` | 2.5, 3.0 | s |
| `gait_period`, `duty_factor` | 1.0, 0.65 | one step cycle; fraction of it each foot is down |
| `step_height`, `max_step_length` | 0.025, 0.06 | m |
| `max_vx`, `max_wz` | 0.08, 0.25 | m/s, rad/s |
| `max_vy` | 0.0 | **keep 0**: no hip roll, so no sideways steps |
| `max_lin_accel`, `max_ang_accel` | 0.3, 1.0 | ramps |
| `cmd_deadband`, `cmd_timeout` | 0.02, 0.5 | |
| `knee_lead` | 0.0 | send knee angles early (s); can't be measured without feedback |

`check_robot` runs the gait offline with these values and reports the servo range and speed it needs,
so check after every change.

## `payload.yaml`

Boxes added to `base_link` (mass, centre `xyz`, `size`) — frame **x forward, y left, z up**. The CAD counts
8 × 0.165 kg servos and solid printed parts. Weigh the robot. Heavier servos → enable `servo_mass_correction`.
