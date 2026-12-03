"""reBot Arm B601-DM (Damiao motors) over the Damiao USB-CAN bridge.

Python port of the protocol used by ../B601_UDP_Lab/Read-B601Joint1.ps1 and
Invoke-B601BaseDemo.ps1 (same frames, same register numbers).

Serial  : 921600 baud 8N1, USB VID 0x2E88 / PID 0x4603
TX      : 30-byte bridge envelope, CAN ID at [13:15], 8 data bytes at [21:29]
RX      : 16-byte frames  AA 11 08 <canid u32 LE> <8 data bytes> 55
Joints  : motor ID 1..7 (J7 = gripper). Feedback CAN ID 0x10+id,
          POS_VEL command CAN ID 0x100+id, register access via CAN 0x7FF.
"""

from __future__ import annotations

import math
import struct
import time
from dataclasses import dataclass

BRIDGE_VID = 0x2E88
BRIDGE_PID = 0x4603
BAUD = 921600
JOINTS = tuple(range(1, 8))

# Register IDs (DM-J4340P-2EC manual). 9 and 10 are uint32, the rest float32.
REG_ACC = 4
REG_DEC = 5
REG_MAX_SPD = 6
REG_TIMEOUT = 9
REG_CTRL_MODE = 10
REG_PMAX = 21
REG_VMAX = 22
REG_TMAX = 23
REG_KP_ASR = 25
REG_KI_ASR = 26
REG_KP_APR = 27
REG_KI_APR = 28
UINT_REGISTERS = {REG_TIMEOUT, REG_CTRL_MODE}
REGISTER_NAMES = {
    REG_ACC: "ACC", REG_DEC: "DEC", REG_MAX_SPD: "MAX_SPD", REG_TIMEOUT: "TIMEOUT",
    REG_CTRL_MODE: "CTRL_MODE", REG_PMAX: "PMAX", REG_VMAX: "VMAX", REG_TMAX: "TMAX",
    REG_KP_ASR: "KP_ASR", REG_KI_ASR: "KI_ASR", REG_KP_APR: "KP_APR", REG_KI_APR: "KI_APR",
}

MODE_MIT = 1
MODE_POS_VEL = 2
MODE_VEL = 3

STATUS_DISABLED = 0
STATUS_ENABLED = 1

_ENABLE = bytes([0xFF] * 7 + [0xFC])
_DISABLE = bytes([0xFF] * 7 + [0xFD])


class DamiaoError(RuntimeError):
    pass


def build_frame(can_id: int, data: bytes) -> bytes:
    """30-byte bridge envelope (same layout as dmBots motor-sdk DM_CAN.py)."""
    if len(data) != 8:
        raise ValueError("CAN payload must be 8 bytes")
    f = bytearray(30)
    f[0], f[1], f[2], f[3], f[4], f[8] = 0x55, 0xAA, 30, 3, 1, 10
    f[13] = can_id & 0xFF
    f[14] = (can_id >> 8) & 0xFF
    f[18] = 8
    f[21:29] = data
    return bytes(f)


def pop_rx_frames(buf: bytearray) -> list[tuple[int, bytes]]:
    """Extract complete 16-byte bridge frames from buf (consumed in place)."""
    out: list[tuple[int, bytes]] = []
    i = 0
    while i + 16 <= len(buf):
        if buf[i] == 0xAA and buf[i + 15] == 0x55 and buf[i + 1] == 0x11 and buf[i + 2] == 8:
            can_id = int.from_bytes(buf[i + 3:i + 7], "little")
            out.append((can_id, bytes(buf[i + 7:i + 15])))
            i += 16
        else:
            i += 1
    del buf[:i]
    return out


@dataclass(frozen=True)
class JointLimits:
    pmax_rad: float
    vmax_rad_s: float
    tmax_nm: float


@dataclass(frozen=True)
class JointState:
    joint: int
    status: int
    position_raw: int
    position_deg: float
    velocity_deg_s: float
    torque_nm: float
    t_mos_c: int
    t_rotor_c: int
    frame: str


def decode_feedback(joint: int, data: bytes, lim: JointLimits) -> JointState:
    pos_raw = (data[1] << 8) | data[2]
    vel_raw = (data[3] << 4) | (data[4] >> 4)
    tq_raw = ((data[4] & 0x0F) << 8) | data[5]
    pos = (pos_raw - 32767.5) * (2.0 * lim.pmax_rad / 65535.0)
    vel = (vel_raw / 4095.0 * 2.0 - 1.0) * lim.vmax_rad_s
    tq = (tq_raw / 4095.0 * 2.0 - 1.0) * lim.tmax_nm
    return JointState(
        joint=joint, status=data[0] >> 4, position_raw=pos_raw,
        position_deg=math.degrees(pos), velocity_deg_s=math.degrees(vel), torque_nm=tq,
        t_mos_c=data[6], t_rotor_c=data[7], frame=data.hex("-").upper(),
    )


class DamiaoBus:
    """Low-level access. `port` is a pyserial-like object (write/read/in_waiting/reset_input_buffer)."""

    def __init__(self, port):
        self.port = port
        self._buf = bytearray()

    # ---- opening -------------------------------------------------------
    @staticmethod
    def find_port() -> str:
        from serial.tools import list_ports

        hits = [p.device for p in list_ports.comports() if p.vid == BRIDGE_VID and p.pid == BRIDGE_PID]
        if len(hits) != 1:
            raise DamiaoError(
                f"Damiao USB-CAN bridge (VID 2E88 PID 4603) not found uniquely: {hits or 'none'}. "
                "Pass --port COMx explicitly."
            )
        return hits[0]

    @classmethod
    def open(cls, port_name: str | None = None) -> "DamiaoBus":
        import serial

        name = port_name or cls.find_port()
        port = serial.Serial(name, BAUD, bytesize=8, parity="N", stopbits=1, timeout=0, write_timeout=0.5)
        time.sleep(0.15)
        return cls(port)

    def close(self) -> None:
        self.port.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # ---- raw I/O ---------------------------------------------------------
    def send(self, can_id: int, data: bytes) -> None:
        self.port.write(build_frame(can_id, data))

    def _flush_rx(self) -> None:
        self.port.reset_input_buffer()
        self._buf.clear()

    def _wait_for(self, predicate, timeout_s: float):
        deadline = time.perf_counter() + timeout_s
        while time.perf_counter() < deadline:
            n = self.port.in_waiting
            if n:
                self._buf += self.port.read(min(n, 4096))
                for can_id, data in pop_rx_frames(self._buf):
                    if predicate(can_id, data):
                        return data
            else:
                time.sleep(0.001)
        return None

    # ---- motor commands --------------------------------------------------
    def query_status(self, joint: int, timeout_s: float = 0.06) -> bytes | None:
        """Ask for one feedback frame (0xCC). Returns raw 8 data bytes or None."""
        self._flush_rx()
        self.send(0x7FF, bytes([joint, 0, 0xCC, 0, 0, 0, 0, 0]))
        return self._wait_for(
            lambda cid, d: cid == 0x10 + joint and (d[0] & 0x0F) == joint, timeout_s
        )

    def read_register(self, joint: int, reg: int, timeout_s: float = 0.2) -> float | int:
        self._flush_rx()
        self.send(0x7FF, bytes([joint, 0, 0x33, reg, 0, 0, 0, 0]))
        d = self._wait_for(
            lambda cid, d: cid == 0x10 + joint and d[0] == joint and d[1] == 0 and d[2] == 0x33 and d[3] == reg,
            timeout_s,
        )
        if d is None:
            raise DamiaoError(f"J{joint}: no reply for register {reg} within {timeout_s*1000:.0f} ms")
        if reg in UINT_REGISTERS:
            return struct.unpack("<I", d[4:8])[0]
        value = struct.unpack("<f", d[4:8])[0]
        if not math.isfinite(value):
            raise DamiaoError(f"J{joint}: invalid value in register {reg}")
        return value

    def write_register(self, joint: int, reg: int, value: float | int) -> None:
        """Write to RAM (not saved to flash) and verify by reading back."""
        packed = struct.pack("<I", int(value)) if reg in UINT_REGISTERS else struct.pack("<f", float(value))
        self.send(0x7FF, bytes([joint, 0, 0x55, reg]) + packed)
        time.sleep(0.01)
        back = self.read_register(joint, reg)
        if (reg in UINT_REGISTERS and back != int(value)) or (
            reg not in UINT_REGISTERS and abs(back - float(value)) > 1e-6 * max(1.0, abs(float(value)))
        ):
            raise DamiaoError(f"J{joint}: register {reg} readback {back} != {value}")

    def enable(self, joint: int) -> None:
        self.send(0x100 + joint, _ENABLE)

    def disable(self, joint: int) -> None:
        self.send(0x100 + joint, _DISABLE)

    def pos_vel(self, joint: int, pos_rad: float, vel_rad_s: float) -> None:
        self.send(0x100 + joint, struct.pack("<ff", pos_rad, vel_rad_s))
