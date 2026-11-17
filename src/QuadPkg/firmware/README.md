# ESP32 firmware: `esp32_pwm_bridge`

For **any ESP32 dev board** (classic ESP32: WROOM-32 / WROVER) with the 8 servos' signal wires on 8 GPIO pins.
It's a plain pulse generator:

```
Jetson / laptop  ==USB 921600 baud==>  ESP32  ==8 GPIO, 50 Hz servo pulses (LEDC)==>  8 PWM servos
```

* No maths on the ESP32. Kinematics, the knee linkage, calibration and safety are all in `QuadPkg/hardware/`.
* **The pin list is NOT in the firmware**: the Jetson sends it from `config/hardware.yaml` (`gpio_pin`) at
  start-up. Rewire → edit the yaml, no re-flash.
* After reset every pin is LOW (no pulses, servos limp) until the Jetson has sent the pins, pulse widths
  and then "outputs on". The servos never jump to a random default.
* Watchdog: USB silent for 500 ms → hold the last pulses (default) or go limp (`watchdog_outputs_off: true`).
* Optional battery voltage: wire a divider to an ADC1 pin and set `VSENSE_PIN` / `VSENSE_RATIO` at the
  top of `pwm_bridge.cpp`, then `/quad/battery_voltage` works and `min_voltage` warnings make sense.

| File | What it is |
|---|---|
| `esp32_pwm_bridge/esp32_pwm_bridge.ino` | Open this in the Arduino IDE (it only contains a comment) |
| `esp32_pwm_bridge/pwm_bridge.cpp` | The actual code. No extra libraries. Arduino-ESP32 core 2.x **and** 3.x |

> There's no ready-made `.bin` for this version (the old `bin/` was the ST3215 relay, moved to
> `legacy/`). Build it once with option A or B.

---

## Option A: Arduino IDE

1. Install **Arduino IDE 2**.
2. *File → Preferences → Additional boards manager URLs*:
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
   then *Tools → Board → Boards Manager* → install **esp32** by Espressif.
3. *File → Open* → `firmware/esp32_pwm_bridge/esp32_pwm_bridge.ino` (both files open as tabs).
4. *Tools → Board* → **ESP32 Dev Module**. *Tools → Port* → your board.
5. **Upload**. If it hangs at `Connecting...`, hold the board's **BOOT** button until it starts.

Close the Serial Monitor afterwards — only one program can use the port.

## Option B: terminal (`arduino-cli`), e.g. on the Jetson

```bash
arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index && arduino-cli core install esp32:esp32
cd ~/quadruped_ws_v03/src/QuadPkg/firmware/esp32_pwm_bridge
arduino-cli compile --fqbn esp32:esp32:esp32 . && arduino-cli upload --fqbn esp32:esp32:esp32 -p /dev/ttyUSB0 .
```
> **Breakdown**
> - The first line tells arduino-cli where Espressif's board package lives. The second installs it (one time).
> - `--fqbn esp32:esp32:esp32` = "ESP32 Dev Module". `-p` = the board's USB port (`ls /dev/ttyUSB* /dev/ttyACM*`).

## Check it

```bash
ros2 run QuadPkg servo_tool ping
```
Expected: `ESP32 firmware v1, protocol v2` and `pins accepted: fl_hip=GPIO13, ...`.
`firmware speaks protocol v1` means the old ST3215 firmware is still on the board — flash this one.

## Frame format (only if you want to look under the hood)

`0xAA 0x55 | type | len | payload | crc8` (CRC-8, poly 0x07, over type+len+payload). Python side:
`QuadPkg/hardware/protocol.py`. `test/test_hardware.py` checks both files use the same numbers.

| Jetson → ESP32 | payload | ESP32 → Jetson |
|---|---|---|
| 0x01 HELLO | – | 0x81 [proto 2, fw, max servos] |
| 0x02 CONFIG | n, gpio[n], pwm_hz u16, state_hz u8, watchdog_ms u16, wd_off u8, pulse_min u16, pulse_max u16 | 0x82 [ok, n, bad-pin mask u16] |
| 0x03 TARGETS | n, pulse_us[n] u16 | – (50 Hz, no reply) |
| 0x04 OUTPUT | mask u16, on u8 | 0x84 [ok, mask on u16] |
| | | 0x90 STATE t_ms u32, n, outputs mask u16, flags, vbat_mv u16, pulse_us[n] |
| | | 0x9F LOG text |
