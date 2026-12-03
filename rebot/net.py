"""White-arm angles over the network (UDP), for teleop between two PCs.

Leader PC (white Arm 102):  reads the 7 servo angles and sends one small UDP packet per sample.
Follower PC (silver B601):   LeaderReceiver keeps the newest packet; teleop reads angles from it.

Packet (little-endian, 44 bytes): b"RB01", uint32 seq, float64 sender time (s), 7 x float32 angles
(deg, NaN = that servo did not answer). UDP so a late packet never delays a newer one.

Safety: if no fresh packet arrives for STALE_S, reads raise LeaderLost (a SoftFault), so teleop
ramps the silver arm back to its start pose and disables it, the same as a torque stop.
"""

from __future__ import annotations

import math
import socket
import struct
import threading
import time

from .teleop import SoftFault

DEFAULT_PORT = 50601
MAGIC = b"RB01"
_FMT = "<4sId7f"
PACKET_SIZE = struct.calcsize(_FMT)
N_SERVOS = 7
STALE_S = 2.0          # default: no packet for this long = connection lost


class LeaderLost(SoftFault):
    """The white arm's angles stopped arriving (or that servo did not answer)."""


def pack(seq: int, angles: list[float | None]) -> bytes:
    vals = [math.nan if a is None else float(a) for a in angles]
    return struct.pack(_FMT, MAGIC, seq & 0xFFFFFFFF, time.time(), *vals)


def unpack(data: bytes):
    if len(data) != PACKET_SIZE:
        return None
    magic, seq, t, *angles = struct.unpack(_FMT, data)
    if magic != MAGIC:
        return None
    return seq, t, angles


class LeaderSender:
    def __init__(self, host: str, port: int = DEFAULT_PORT):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.seq = 0

    def send(self, angles: list[float | None]) -> None:
        self.seq += 1
        self.sock.sendto(pack(self.seq, angles), self.addr)

    def close(self) -> None:
        self.sock.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class LeaderReceiver:
    """Listens in a background thread and keeps only the newest packet."""

    def __init__(self, port: int = DEFAULT_PORT, allow_host: str | None = None, stale_s: float = STALE_S):
        self.stale_s = stale_s
        self.allow_ip = socket.gethostbyname(allow_host) if allow_host else None
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", port))
        self.sock.settimeout(0.2)
        self.port = port
        self._lock = threading.Lock()
        self.angles: list[float] = [math.nan] * N_SERVOS
        self.last_rx = 0.0              # perf_counter of the newest packet (0 = none yet)
        self.last_seq = None
        self.sender = None
        self.packets = 0
        self.lost = 0                   # sequence gaps
        self.out_of_order = 0
        self.rejected = 0               # wrong size / magic / sender
        self._stop = False
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        while not self._stop:
            try:
                data, addr = self.sock.recvfrom(256)
            except (socket.timeout, OSError):
                continue
            if self.allow_ip and addr[0] != self.allow_ip:
                self.rejected += 1
                continue
            p = unpack(data)
            if p is None:
                self.rejected += 1
                continue
            seq, _t, angles = p
            with self._lock:
                if self.last_seq is not None:
                    gap = (seq - self.last_seq) & 0xFFFFFFFF
                    if gap == 0 or gap > 0x7FFFFFFF:      # duplicate or older than what we have
                        self.out_of_order += 1
                        continue
                    self.lost += gap - 1
                self.last_seq = seq
                self.angles = angles
                self.last_rx = time.perf_counter()
                self.sender = addr
                self.packets += 1

    def age_s(self) -> float:
        return math.inf if self.last_rx == 0 else time.perf_counter() - self.last_rx

    def wait_first(self, timeout_s: float) -> bool:
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout_s:
            if self.last_rx:
                return True
            time.sleep(0.05)
        return False

    def read(self, sid: int) -> float:
        with self._lock:
            age = self.age_s()
            a = self.angles[sid]
        if age > self.stale_s:
            raise LeaderLost(f"no data from the white arm PC for {age:.2f} s (network)")
        if math.isnan(a):
            raise LeaderLost(f"white servo {sid} did not answer on the white arm PC")
        return a

    def close(self) -> None:
        self._stop = True
        self._thread.join(1.0)
        self.sock.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
