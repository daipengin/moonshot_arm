"""Fake Damiao USB-CAN bridge so the code can be exercised without the robot.

It answers status queries, register reads/writes, enable/disable and POS_VEL commands
for 7 motors, moving each enabled motor toward its target at the commanded speed.
"""

from __future__ import annotations

import math
import struct
import time

from .damiao import (
    MODE_POS_VEL, REG_ACC, REG_CTRL_MODE, REG_DEC, REG_KI_APR, REG_KI_ASR, REG_KP_APR,
    REG_KP_ASR, REG_MAX_SPD, REG_PMAX, REG_TIMEOUT, REG_TMAX, REG_VMAX, UINT_REGISTERS,
)


class _Motor:
    def __init__(self, mid: int, pos_deg: float):
        self.id = mid
        self.pos = math.radians(pos_deg)
        self.target = self.pos
        self.speed = 0.0
        self.vel = 0.0
        self.enabled = False
        self.hard_max_deg: float | None = None   # mechanical end (only + side)
        self.regs = {
            REG_ACC: 2.0, REG_DEC: -2.0, REG_MAX_SPD: 600.0, REG_TIMEOUT: 0,
            REG_CTRL_MODE: MODE_POS_VEL, REG_PMAX: 12.5, REG_VMAX: 10.0, REG_TMAX: 28.0,
            REG_KP_ASR: 0.00384, REG_KI_ASR: 0.002, REG_KP_APR: 54.0, REG_KI_APR: 0.0,
        }

    def step(self, dt: float):
        if not self.enabled:
            self.vel = 0.0
            return
        err = self.target - self.pos
        move = max(-self.speed * dt, min(self.speed * dt, err))
        self.pos += move
        if self.hard_max_deg is not None and self.pos > math.radians(self.hard_max_deg):
            self.pos = math.radians(self.hard_max_deg)
            move = 0.0
        self.vel = move / dt if dt > 0 else 0.0

    def feedback(self) -> bytes:
        pmax, vmax, tmax = self.regs[REG_PMAX], self.regs[REG_VMAX], self.regs[REG_TMAX]
        p = max(0, min(65535, round((self.pos + pmax) / (2 * pmax) * 65535)))
        v = max(0, min(4095, round((self.vel + vmax) / (2 * vmax) * 4095)))
        tq = 0.05 if self.enabled else 0.0
        if self.enabled and self.hard_max_deg is not None:   # pressing against the end
            if self.pos >= math.radians(self.hard_max_deg) - 1e-6:
                tq += 0.2 * max(0.0, math.degrees(self.target - self.pos))
        t = max(0, min(4095, round((min(tmax, tq) + tmax) / (2 * tmax) * 4095)))
        status = 1 if self.enabled else 0
        return bytes([(status << 4) | self.id, p >> 8, p & 0xFF, v >> 4, ((v & 0xF) << 4) | (t >> 8),
                      t & 0xFF, 30, 30])


class FakeBridge:
    """pyserial-compatible enough for DamiaoBus."""

    def __init__(self, start_deg=(76.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)):
        self.motors = {i + 1: _Motor(i + 1, d) for i, d in enumerate(start_deg)}
        self.motors[7].hard_max_deg = 22.0   # gripper closed end, as on the real arm
        self._rx = bytearray()
        self._t = time.perf_counter()

    def _tick(self):
        now = time.perf_counter()
        dt, self._t = now - self._t, now
        for m in self.motors.values():
            m.step(dt)

    def _reply(self, can_id: int, data: bytes):
        self._rx += bytes([0xAA, 0x11, 8]) + can_id.to_bytes(4, "little") + data + bytes([0x55])

    # pyserial-ish API
    @property
    def in_waiting(self) -> int:
        self._tick()
        return len(self._rx)

    def read(self, n: int) -> bytes:
        out = bytes(self._rx[:n])
        del self._rx[:n]
        return out

    def reset_input_buffer(self):
        self._rx.clear()

    def close(self):
        pass

    def write(self, frame: bytes) -> int:
        self._tick()
        assert len(frame) == 30 and frame[0] == 0x55 and frame[1] == 0xAA
        can_id = frame[13] | (frame[14] << 8)
        d = frame[21:29]
        if can_id == 0x7FF:
            m = self.motors.get(d[0])
            if m is None:
                return 30
            if d[2] == 0xCC:
                self._reply(0x10 + m.id, m.feedback())
            elif d[2] in (0x33, 0x55):
                reg = d[3]
                if d[2] == 0x55:
                    m.regs[reg] = (struct.unpack("<I", d[4:8])[0] if reg in UINT_REGISTERS
                                   else struct.unpack("<f", d[4:8])[0])
                val = m.regs.get(reg, 0)
                packed = struct.pack("<I", int(val)) if reg in UINT_REGISTERS else struct.pack("<f", float(val))
                self._reply(0x10 + m.id, bytes([m.id, 0, d[2], reg]) + packed)
        elif 0x101 <= can_id <= 0x107:
            m = self.motors[can_id - 0x100]
            if d == bytes([0xFF] * 7 + [0xFC]):
                m.enabled = True
            elif d == bytes([0xFF] * 7 + [0xFD]):
                m.enabled = False
            else:
                m.target, m.speed = struct.unpack("<ff", d)
            self._reply(0x10 + m.id, m.feedback())
        return 30
