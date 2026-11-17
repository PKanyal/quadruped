"""
protocol.py -- bytes spoken between the Jetson and the ESP32 firmware
(firmware/esp32_pwm_bridge/pwm_bridge.cpp). Pure Python, no ROS, no serial.

Every frame:   0xAA 0x55 | type | len | payload (len bytes) | crc8 over type+len+payload
Numbers are little-endian. Protocol v2 = PWM servos on ESP32 GPIO pins (v1 was the ST3215 bus).

  Jetson -> ESP32                                   ESP32 -> Jetson
  0x01 HELLO                                        0x81 [proto, fw, max_servos]
  0x02 CONFIG  n, gpio[n], pwm_hz u16, state_hz u8, 0x82 [ok, n, bad_pin_mask u16]
               watchdog_ms u16, watchdog_off u8,
               pulse_min u16, pulse_max u16
  0x03 TARGETS n, pulse_us[n] u16                   (no reply)
  0x04 OUTPUT  mask u16, on u8                      0x84 [ok, outputs_on_mask u16]
                                                    0x90 STATE t_ms u32, n, out_mask u16, flags u8,
                                                               vbat_mv u16, pulse_us[n] u16
                                                    0x9F LOG text
"""
import struct
from dataclasses import dataclass

HELLO, CONFIG, TARGETS, OUTPUT = 0x01, 0x02, 0x03, 0x04
E_HELLO, E_CONFIG, E_OUTPUT, E_STATE, E_LOG = 0x81, 0x82, 0x84, 0x90, 0x9F

PROTO_VERSION = 2
MAX_SERVOS = 16

FLAG_WATCHDOG, FLAG_CONFIGURED, FLAG_TARGETS = 1, 2, 4


def crc8(data, crc=0):
    """CRC-8, polynomial 0x07 (same function as in the firmware)."""
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def encode(ftype, payload=b""):
    payload = bytes(payload)
    if len(payload) > 255:
        raise ValueError("payload too long")
    body = bytes([ftype, len(payload)]) + payload
    return b"\xAA\x55" + body + bytes([crc8(body)])


class FrameParser:
    """Feed it raw bytes from the serial port; it returns complete, valid frames."""

    def __init__(self):
        self.buf = bytearray()
        self.bad_crc = 0

    def feed(self, data):
        self.buf += data
        frames = []
        while True:
            start = self.buf.find(b"\xAA\x55")
            if start < 0:
                del self.buf[:-1]
                return frames
            del self.buf[:start]
            if len(self.buf) < 4:
                return frames
            n = self.buf[3]
            if len(self.buf) < 5 + n:
                return frames
            body = bytes(self.buf[2:4 + n])
            if crc8(body) == self.buf[4 + n]:
                frames.append((body[0], body[2:]))
                del self.buf[:5 + n]
            else:
                self.bad_crc += 1
                del self.buf[:2]


# ------------------------------------------------------------------ builders
def build_config(gpio_pins, pwm_hz=50, state_hz=20, watchdog_ms=500, watchdog_off=False,
                 pulse_min=500, pulse_max=2500):
    if not 0 < len(gpio_pins) <= MAX_SERVOS:
        raise ValueError(f"need 1..{MAX_SERVOS} gpio pins")
    return encode(CONFIG, bytes([len(gpio_pins)] + [int(p) & 0xFF for p in gpio_pins])
                  + struct.pack("<HBHBHH", int(pwm_hz), int(state_hz), int(watchdog_ms),
                                1 if watchdog_off else 0, int(pulse_min), int(pulse_max)))


def build_targets(pulses_us):
    return encode(TARGETS, bytes([len(pulses_us)]) + struct.pack(f"<{len(pulses_us)}H",
                                                                  *[int(round(p)) for p in pulses_us]))


def build_output(mask, on):
    return encode(OUTPUT, struct.pack("<HB", int(mask) & 0xFFFF, 1 if on else 0))


# ------------------------------------------------------------------ decoders
@dataclass
class BoardState:
    t_ms: int
    outputs: list        # bool per servo: pulses are being output
    watchdog: bool       # watchdog fired (host was silent)
    configured: bool
    targets_valid: bool
    vbat: float          # volts, 0.0 = not measured (no divider wired)
    pulses: list         # us per servo, what the ESP32 holds as target


def decode_state(payload):
    t_ms, n, mask, flags, mv = struct.unpack_from("<IBHBH", payload, 0)
    pulses = list(struct.unpack_from(f"<{n}H", payload, 10))
    return BoardState(t_ms, [bool(mask & (1 << i)) for i in range(n)], bool(flags & FLAG_WATCHDOG),
                      bool(flags & FLAG_CONFIGURED), bool(flags & FLAG_TARGETS), mv / 1000.0, pulses)


def decode_config_ack(payload):
    """-> (ok, bad_pin_indices)"""
    ok, n, bad = payload[0], payload[1], struct.unpack_from("<H", payload, 2)[0]
    return bool(ok), [i for i in range(max(n, 16)) if bad & (1 << i)]


def decode_output_ack(payload):
    ok, mask = payload[0], struct.unpack_from("<H", payload, 1)[0]
    return bool(ok), mask
