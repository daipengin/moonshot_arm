"""White reBot Arm 102 (leader): read FashionStar single-turn servo angles.

Port of Read-ServoAngle in ../B601_UDP_Lab/Read-Arm102Leader.ps1.
Serial 1,000,000 baud 8N1 via CH340 (VID 0x1A86 PID 0x7523). Servo IDs 0..6.
Query  : 12 4C 0A 01 <id> <checksum>
Reply  : 05 1C 0A 03 <id> <int16 LE angle*10> <sum of first 7 bytes mod 256>
Angles are in each servo's own frame (not the same as B601 joint angles).
"""

from __future__ import annotations

import struct
import time
from dataclasses import dataclass

CH340_VID = 0x1A86
CH340_PID = 0x7523
BAUD = 1_000_000
SERVO_IDS = tuple(range(7))


@dataclass(frozen=True)
class ServoReading:
    servo_id: int
    status: str          # ok / timeout / checksum_error
    angle_deg: float | None
    query_ms: float


class Arm102:
    def __init__(self, port):
        self.port = port

    @staticmethod
    def find_port() -> str:
        from serial.tools import list_ports

        hits = [p.device for p in list_ports.comports() if p.vid == CH340_VID and p.pid == CH340_PID]
        if len(hits) != 1:
            raise RuntimeError(f"CH340 (Arm 102) not found uniquely: {hits or 'none'}. Pass --port COMx.")
        return hits[0]

    @classmethod
    def open(cls, port_name: str | None = None) -> "Arm102":
        import serial

        return cls(serial.Serial(port_name or cls.find_port(), BAUD, timeout=0, write_timeout=0.3))

    def close(self):
        self.port.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def read_angle(self, servo_id: int, timeout_s: float = 0.3) -> ServoReading:
        query = bytes([0x12, 0x4C, 0x0A, 0x01, servo_id, (0x12 + 0x4C + 0x0A + 0x01 + servo_id) & 0xFF])
        self.port.reset_input_buffer()
        t0 = time.perf_counter()
        self.port.write(query)
        window = bytearray()
        status = "timeout"
        while time.perf_counter() - t0 < timeout_s:
            chunk = self.port.read(64)
            if not chunk:
                time.sleep(0.0005)
                continue
            window += chunk
            while len(window) >= 8:
                if window[:5] == bytes([0x05, 0x1C, 0x0A, 0x03, servo_id]):
                    if sum(window[:7]) & 0xFF == window[7]:
                        angle = struct.unpack("<h", bytes(window[5:7]))[0] / 10.0
                        return ServoReading(servo_id, "ok", angle, (time.perf_counter() - t0) * 1000)
                    status = "checksum_error"
                del window[0]
        return ServoReading(servo_id, status, None, (time.perf_counter() - t0) * 1000)

    def read_all(self) -> list[ServoReading]:
        out = []
        for i in SERVO_IDS:
            out.append(self.read_angle(i))
            time.sleep(0.005)
        return out
