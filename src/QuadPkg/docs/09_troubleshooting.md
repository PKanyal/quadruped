# 09 · Troubleshooting

## Start-up / connection

| Message / symptom | Cause → fix |
|---|---|
| `No answer from the ESP32 on /dev/ttyUSB0` | wrong port (`ls /dev/ttyUSB* /dev/ttyACM*`), firmware not flashed, `servo_tool` still running, user not in `dialout` |
| `firmware speaks protocol v1` | the old ST3215 firmware is still on the board → flash `firmware/esp32_pwm_bridge` |
| `ESP32 refused the pin list ... fl_drive=GPIO7` | that pin can't be used (6–11 flash, 34–39 input-only, 1/3 USB) or is listed twice |
| `refusing to enable: calibrated: false` | do doc 05 steps 4–6, `calib --write` your **source** yaml, **rebuild** |
| `start_pose ... not reachable` | `start_pose` / `sit_height` outside the knee range — use `"sit"` with `sit_height` ≥ 0.08 |
| `no STATE from the ESP32` | USB cable, ESP32 brown-out (servo current pulling the 5 V/USB down → separate supplies, common GND) |
| `ESP32 reports outputs OFF while enabled` | ESP32 reset (brown-out!) or watchdog with `watchdog_outputs_off: true`; bridge disables itself |

## Servos

| Symptom | Cause → fix |
|---|---|
| servo doesn't move at all | no common GND; servo not powered; wrong `gpio_pin` (`servo_tool pulse <servo> 1600` and watch) |
| jitter / buzzing at rest | 3.3 V signal too weak for this servo (level shifter), noisy supply (bulk capacitor), loose GND |
| one leg moves the wrong way | `direction` — `servo_tool jog <servo> 10 --write $SRC` |
| moves the right way but too far / not far enough | `us_per_deg` wrong (180 vs 270° servo) — `servo_tool travel` with the horn only |
| a leg is off by a constant angle | `offset_us` — `servo_tool calib`. Offset > 10°: remount the horn one tooth over |
| legs fine on the box, but the body tilts standing | trim with the robot standing: `servo_tool ref` on the floor, compare hip-axis heights (211.7 mm) |
| servo hot after a few minutes | it's fighting something: binding linkage, leg touching the body, feet slipping into a strained stance. No stall detection exists — check by hand |
| robot doesn't go limp on K | your servos hold without pulses → add a power switch / relay on the servo supply |

## Walking

| Symptom | Cause → fix |
|---|---|
| `commands refused (knee linkage would lock up)` | the gait asks for a knee outside 52…130° → smaller `step_height`/`max_step_length`, `stand_height` nearer 0.14 |
| body rocks side to side | COM off-centre sideways (`check_robot` section 3) — no hip roll can correct it, balance the payload |
| walks forward slowly / slips | steps too short for the floor; feet need grip (rubber caps on the 11 mm foot balls) |
| turning drifts / scuffs | expected a little: tank steering slips the feet sideways. Lower `max_wz` |
| legs lag behind (watch in slow motion) | gait faster than the servos: `gait_period` up, `step_height` down; check `check_robot` speed % |
| A / D don't strafe | by design: no hip roll. They turn |
| sim works, real doesn't | sim torque is higher, and sim knees are direct-drive: check real servo voltage, `check_robot --stall <yours>` |
