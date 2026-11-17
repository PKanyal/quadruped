"""A Python copy of firmware/esp32_pwm_bridge's behaviour, on a pseudo-terminal. Tests only (Linux)."""
import os
import select
import struct
import threading
import time
import tty

from QuadPkg.hardware import protocol as P


def pin_usable(p):
    return 0 <= p <= 33 and not 6 <= p <= 11 and p not in (1, 3)


class FakeEsp32:
    def __init__(self):
        self.master, slave = os.openpty()
        tty.setraw(slave)
        self.port = os.ttyname(slave)
        self._slave = slave
        self.n, self.pins, self.pulses, self.out = 0, [], [], []
        self.targets_valid = False
        self.pmin, self.pmax = 500, 2500
        self.state_hz = 20
        self.running = True
        self.parser = P.FrameParser()
        self._threads = [threading.Thread(target=self._rx, daemon=True), threading.Thread(target=self._tx, daemon=True)]
        for t in self._threads:
            t.start()

    def _send(self, ftype, payload=b""):
        os.write(self.master, P.encode(ftype, payload))

    def _rx(self):
        while self.running:
            try:
                if not select.select([self.master], [], [], 0.05)[0]:
                    continue
                data = os.read(self.master, 512)
            except (OSError, ValueError):
                return
            for ftype, p in self.parser.feed(data):
                self.handle(ftype, p)

    def _tx(self):
        while self.running:
            time.sleep(1.0 / self.state_hz)
            if self.n:
                mask = sum(1 << i for i, o in enumerate(self.out) if o)
                flags = 2 | (4 if self.targets_valid else 0)
                self._send(P.E_STATE, struct.pack("<IBHBH", int(time.monotonic() * 1000) & 0xFFFFFFFF, self.n,
                                                  mask, flags, 0) + struct.pack(f"<{self.n}H", *self.pulses))

    def handle(self, ftype, p):
        if ftype == P.HELLO:
            self._send(P.E_HELLO, bytes([P.PROTO_VERSION, 1, 16]))
        elif ftype == P.CONFIG:
            n = p[0]
            pins = [struct.unpack("b", bytes([b]))[0] for b in p[1:1 + n]]
            bad = sum(1 << i for i, pp in enumerate(pins) if not pin_usable(pp) or pp in pins[:i])
            if bad:
                self._send(P.E_CONFIG, bytes([0, n]) + struct.pack("<H", bad))
                return
            _, self.state_hz, _, _, self.pmin, self.pmax = struct.unpack_from("<HBHBHH", p, 1 + n)
            self.n, self.pins, self.pulses, self.out = n, pins, [1500] * n, [False] * n
            self.targets_valid = False
            self._send(P.E_CONFIG, bytes([1, n, 0, 0]))
        elif ftype == P.TARGETS and p[0] == self.n:
            self.pulses = [min(max(v, self.pmin), self.pmax) for v in struct.unpack_from(f"<{self.n}H", p, 1)]
            self.targets_valid = True
        elif ftype == P.OUTPUT:
            mask, on = struct.unpack("<HB", p)
            ok = 1
            if on and not self.targets_valid:
                ok = 0
            else:
                for i in range(self.n):
                    if mask & (1 << i):
                        self.out[i] = bool(on)
            m = sum(1 << i for i, o in enumerate(self.out) if o)
            self._send(P.E_OUTPUT, bytes([ok]) + struct.pack("<H", m))

    def close(self):
        # stop the threads BEFORE closing the fds: a reused fd number must never reach an old thread
        self.running = False
        for t in self._threads:
            t.join(timeout=1.0)
        os.close(self.master)
        os.close(self._slave)
