"""High-level, guarded control of the silver reBot Arm B601-DM.

Safety behaviour follows ../B601_UDP_Lab/Invoke-B601BaseDemo.ps1:
  * all joints must start disabled (status 0) and the moved joint must be in POS_VEL mode
  * the joint must be at rest before enabling
  * the drive's communication TIMEOUT is set (if it was 0) so the motor stops when
    commands stop arriving, and restored afterwards
  * the target is ramped in software; every cycle checks status, torque and tracking error
  * the joint is always disabled in `finally`, and the disable is confirmed by feedback
Gains and other drive settings are never written.
"""

from __future__ import annotations

import csv
import json
import math
import time
import uuid
from dataclasses import asdict, dataclass, field
from pathlib import Path

from .damiao import (
    JOINTS, MODE_POS_VEL, REG_CTRL_MODE, REG_PMAX, REG_TIMEOUT, REG_TMAX, REG_VMAX,
    STATUS_DISABLED, STATUS_ENABLED, DamiaoBus, DamiaoError, JointLimits, JointState,
    decode_feedback,
)

ENCODER_GUARD_DEG = 140.0       # same software guard as the PowerShell demo (default)
MAX_GUARD_DEG = 700.0           # PMAX 12.5 rad = ±716°; never allow beyond this
SAFE_TIMEOUT_RAW = 4000         # value used in the PowerShell demo


class SafetyStop(RuntimeError):
    pass


@dataclass
class MoveConfig:
    delta_deg: float
    speed_deg_s: float = 2.0
    accel_s: float = 1.0
    hold_s: float = 1.0
    return_to_start: bool = True
    tracking_tol_deg: float = 1.0
    torque_limit_nm: float = 1.0
    cycle_s: float = 0.015
    guard_deg: float = ENCODER_GUARD_DEG
    reach_tol_deg: float = 0.2      # how close the measured position must get to the target
    stall_s: float = 0.0            # >0: torque stop only when also stalled (moved <0.5° in this many
                                    # seconds), so start-up friction is not taken as contact; 3x the
                                    # torque limit still stops at once


@dataclass
class MoveResult:
    trial: str
    joint: int
    result: str = "incomplete"
    start_deg: float | None = None
    target_deg: float | None = None
    reached_deg: float | None = None
    final_deg: float | None = None
    max_tracking_err_deg: float = 0.0
    max_abs_torque_nm: float = 0.0
    enable_attempted: bool = False
    disable_confirmed: bool = False
    error: str = ""
    log_dir: str = ""
    config: dict = field(default_factory=dict)


def ramp_offset(t: float, arc: float, speed: float, accel_s: float) -> float:
    """Trapezoidal-velocity position offset (deg) from 0 to arc (sign kept)."""
    sign = 1.0 if arc >= 0 else -1.0
    arc = abs(arc)
    accel_s = min(accel_s, arc / speed) if speed > 0 else 0.0
    total = arc / speed + accel_s
    if t <= 0:
        return 0.0
    if t >= total:
        return sign * arc
    if accel_s > 0 and t < accel_s:
        return sign * speed * t * t / (2 * accel_s)
    rem = total - t
    if accel_s > 0 and rem < accel_s:
        return sign * (arc - speed * rem * rem / (2 * accel_s))
    return sign * speed * (t - 0.5 * accel_s)


def ramp_duration(arc: float, speed: float, accel_s: float) -> float:
    arc = abs(arc)
    return arc / speed + min(accel_s, arc / speed)


class B601Arm:
    def __init__(self, bus: DamiaoBus):
        self.bus = bus
        self._limits: dict[int, JointLimits] = {}

    # ---- reading -----------------------------------------------------------
    def limits(self, joint: int) -> JointLimits:
        if joint not in self._limits:
            self._limits[joint] = JointLimits(
                pmax_rad=float(self.bus.read_register(joint, REG_PMAX)),
                vmax_rad_s=float(self.bus.read_register(joint, REG_VMAX)),
                tmax_nm=float(self.bus.read_register(joint, REG_TMAX)),
            )
        return self._limits[joint]

    def read_joint(self, joint: int, timeout_s: float = 0.06) -> JointState:
        lim = self.limits(joint)
        data = self.bus.query_status(joint, timeout_s)
        if data is None:
            raise DamiaoError(f"J{joint}: no feedback within {timeout_s*1000:.0f} ms")
        return decode_feedback(joint, data, lim)

    def read_all(self) -> list[JointState | None]:
        out = []
        for j in JOINTS:
            try:
                out.append(self.read_joint(j, 0.2))
            except DamiaoError:
                out.append(None)
        return out

    def disable_all(self) -> None:
        for j in JOINTS:
            self.bus.disable(j)
            time.sleep(0.005)

    # ---- moving --------------------------------------------------------------
    def _rest_position(self, joint: int, torque_limit: float, guard: float = ENCODER_GUARD_DEG) -> float:
        first = self.read_joint(joint)
        last = first
        for _ in range(4):
            time.sleep(0.012)
            last = self.read_joint(joint)
            if (first.status != STATUS_DISABLED or last.status != STATUS_DISABLED
                    or abs(last.position_deg - first.position_deg) > 0.10
                    or abs(last.torque_nm) > torque_limit
                    or abs(last.position_deg) > guard):
                raise SafetyStop(f"J{joint} is not disabled and at rest, or too near the encoder guard")
        return last.position_deg

    def move_joint(self, joint: int, cfg: MoveConfig, log_root: str | Path = "runs",
                   confirm=None) -> MoveResult:
        """Move one joint by cfg.delta_deg (and back if return_to_start).

        `confirm(text) -> bool` is called after the read-only preflight; returning False cancels.
        """
        if joint not in JOINTS:
            raise ValueError("joint must be 1..7")
        if cfg.speed_deg_s <= 0 or cfg.delta_deg == 0:
            raise ValueError("speed must be > 0 and delta must be non-zero")

        res = MoveResult(trial=uuid.uuid4().hex[:8], joint=joint, config=asdict(cfg))
        rows: list[dict] = []
        bus = self.bus
        old_timeout = None
        touched_timeout = False

        # ---------- read-only preflight ----------
        for j in JOINTS:
            st = self.read_joint(j, 0.2)
            if st.status != STATUS_DISABLED:
                raise SafetyStop(f"J{j} status {st.status}: every joint must start disabled (0)")
        mode = bus.read_register(joint, REG_CTRL_MODE)
        if mode != MODE_POS_VEL:
            raise SafetyStop(f"J{joint} control mode is {mode}, expected {MODE_POS_VEL} (POS_VEL). Not changing it.")
        old_timeout = int(bus.read_register(joint, REG_TIMEOUT))
        lim = self.limits(joint)
        drive_speed_rad_s = math.radians(max(1.0, cfg.speed_deg_s * 1.5))
        if lim.vmax_rad_s < drive_speed_rad_s:
            raise SafetyStop(f"J{joint} VMAX {lim.vmax_rad_s} rad/s is below the requested speed")

        if not 0 < cfg.guard_deg <= MAX_GUARD_DEG:
            raise ValueError(f"guard must be in (0, {MAX_GUARD_DEG}]")
        start = self._rest_position(joint, cfg.torque_limit_nm, cfg.guard_deg)
        target = start + cfg.delta_deg
        lo, hi = min(start, target), max(start, target)
        if lo - cfg.tracking_tol_deg < -cfg.guard_deg or hi + cfg.tracking_tol_deg > cfg.guard_deg:
            raise SafetyStop(f"Requested motion exceeds the ±{cfg.guard_deg:.0f}° guard")
        res.start_deg, res.target_deg = start, target

        leg = ramp_duration(cfg.delta_deg, cfg.speed_deg_s, cfg.accel_s)
        t_out_end = 0.4 + leg
        t_back_start = t_out_end + cfg.hold_s
        t_end = (t_back_start + leg + cfg.hold_s) if cfg.return_to_start else t_back_start
        plan = (f"J{joint}: {start:.3f}° → {target:.3f}°"
                + (f" → {start:.3f}°" if cfg.return_to_start else "")
                + f" | {cfg.speed_deg_s}°/s | about {t_end:.1f} s")
        if confirm is not None and not confirm(plan):
            res.result = "cancelled"
            return res

        log_dir = Path(log_root) / f"move_J{joint}_{res.trial}"
        log_dir.mkdir(parents=True, exist_ok=False)
        res.log_dir = str(log_dir)
        clock0 = time.perf_counter()

        def now_ms() -> float:
            return (time.perf_counter() - clock0) * 1000.0

        def log(phase, cmd, st: JointState):
            rows.append(dict(trial=res.trial, phase=phase, t_ms=round(now_ms(), 3),
                             command_deg=cmd, measured_deg=st.position_deg,
                             velocity_deg_s=st.velocity_deg_s, torque_nm=st.torque_nm,
                             status=st.status, frame=st.frame))

        try:
            if old_timeout == 0:
                touched_timeout = True
                bus.write_register(joint, REG_TIMEOUT, SAFE_TIMEOUT_RAW)
            st = self.read_joint(joint)
            if st.status != STATUS_DISABLED or abs(st.position_deg - start) > 0.1:
                raise SafetyStop("Joint changed before enable")

            res.enable_attempted = True
            bus.pos_vel(joint, math.radians(start), drive_speed_rad_s)
            bus.enable(joint)
            bus.pos_vel(joint, math.radians(start), drive_speed_rad_s)

            cmd = start
            hist: list[tuple[float, float]] = []   # (t, measured) for stall detection
            t0 = last = time.perf_counter()
            while True:
                now = time.perf_counter()
                t, dt = now - t0, now - last
                last = now
                if dt > 0.12:
                    raise SafetyStop(f"Control loop stalled ({dt*1000:.0f} ms)")
                if t < t_back_start:
                    cmd = start + ramp_offset(t - 0.4, cfg.delta_deg, cfg.speed_deg_s, cfg.accel_s)
                    phase = "out"
                else:
                    cmd = target - ramp_offset(t - t_back_start, cfg.delta_deg, cfg.speed_deg_s, cfg.accel_s)
                    phase = "back"
                if not cfg.return_to_start and t >= t_back_start:
                    cmd, phase = target, "hold"
                bus.pos_vel(joint, math.radians(cmd), drive_speed_rad_s)
                st = self.read_joint(joint)
                log(phase, cmd, st)

                err = abs(st.position_deg - cmd)
                res.max_tracking_err_deg = max(res.max_tracking_err_deg, err)
                res.max_abs_torque_nm = max(res.max_abs_torque_nm, abs(st.torque_nm))
                if st.status != STATUS_ENABLED:
                    raise SafetyStop(f"Drive status {st.status} during motion")
                if cfg.stall_s > 0:
                    hist.append((t, st.position_deg))
                    while len(hist) > 1 and hist[1][0] <= t - cfg.stall_s:
                        hist.pop(0)
                    stalled = (t - hist[0][0] >= cfg.stall_s
                               and abs(st.position_deg - hist[0][1]) < 0.5)
                    if abs(st.torque_nm) > 3 * cfg.torque_limit_nm or (
                            abs(st.torque_nm) > cfg.torque_limit_nm and stalled):
                        raise SafetyStop(f"Torque {st.torque_nm:.3f} Nm exceeded {cfg.torque_limit_nm} Nm"
                                         + (" (stalled)" if stalled else ""))
                elif abs(st.torque_nm) > cfg.torque_limit_nm:
                    raise SafetyStop(f"Torque {st.torque_nm:.3f} Nm exceeded {cfg.torque_limit_nm} Nm")
                if err > cfg.tracking_tol_deg:
                    raise SafetyStop(f"Tracking error {err:.3f}° exceeded {cfg.tracking_tol_deg}°")
                if phase == "out" and abs(cmd - target) < 1e-6 and abs(st.position_deg - target) <= cfg.reach_tol_deg:
                    res.reached_deg = st.position_deg
                if t >= t_end:
                    break
                time.sleep(cfg.cycle_s)

            if res.reached_deg is None:
                raise SafetyStop(f"Measured position never reached the target within {cfg.reach_tol_deg}°")
            if cfg.return_to_start and abs(st.position_deg - start) > 0.2:
                raise SafetyStop("Measured position did not return to start within 0.2°")
            res.result = "complete"
        except (SafetyStop, DamiaoError) as e:
            res.error = str(e)
        finally:
            if res.enable_attempted:
                for _ in range(3):
                    try:
                        bus.disable(joint)
                        time.sleep(0.015)
                        a, b = self.read_joint(joint), self.read_joint(joint)
                        log("disable", None, b)
                        if a.status == STATUS_DISABLED and b.status == STATUS_DISABLED:
                            res.disable_confirmed = True
                            res.final_deg = b.position_deg
                            break
                    except DamiaoError:
                        pass
                if not res.disable_confirmed:
                    res.result = "incomplete"
                    res.error += " DISABLE UNCONFIRMED - CUT DRIVE POWER."
            if touched_timeout and (not res.enable_attempted or res.disable_confirmed):
                try:
                    bus.write_register(joint, REG_TIMEOUT, old_timeout)
                except DamiaoError:
                    res.error += " Original TIMEOUT restore unconfirmed."
            if rows:
                with open(log_dir / "samples.csv", "w", newline="", encoding="utf-8") as f:
                    w = csv.DictWriter(f, fieldnames=list(rows[0]))
                    w.writeheader()
                    w.writerows(rows)
            (log_dir / "summary.json").write_text(json.dumps(asdict(res), indent=2, ensure_ascii=False),
                                                  encoding="utf-8")
        return res


# ---------------------------------------------------------------------------
# Leader -> follower (white Arm 102 servo drives one B601 joint)
# ---------------------------------------------------------------------------
@dataclass
class FollowConfig:
    leader_id: int = 0              # white Arm 102 servo ID (0 = base)
    scale: float = 1.0              # follower deg per leader deg
    invert: bool = False            # flip direction
    range_deg: float = 20.0         # follower may move start ± range_deg (command is clamped)
    max_speed_deg_s: float = 4.0    # command slew limit
    deadband_deg: float = 0.2       # ignore leader changes smaller than this
    tracking_tol_deg: float = 4.0
    torque_limit_nm: float = 2.5
    duration_s: float = 30.0
    neutral_s: float = 1.0          # leader must stay still this long before enabling
    cycle_s: float = 0.01
    dry_run: bool = False           # read both arms and log the command, never enable
    guard_deg: float = ENCODER_GUARD_DEG
    abs_min_deg: float | None = None  # optional absolute follower limits (deg)
    abs_max_deg: float | None = None


@dataclass
class FollowResult:
    trial: str
    joint: int
    result: str = "incomplete"
    start_deg: float | None = None
    leader_neutral_deg: float | None = None
    final_deg: float | None = None
    samples: int = 0
    max_tracking_err_deg: float = 0.0
    max_abs_torque_nm: float = 0.0
    enable_attempted: bool = False
    disable_confirmed: bool = False
    stopped_by_user: bool = False
    error: str = ""
    log_dir: str = ""
    config: dict = field(default_factory=dict)


def _wrap180(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def follow_joint(arm: B601Arm, joint: int, leader_read, cfg: FollowConfig,
                 log_root: str | Path = "runs", confirm=None, report=print) -> FollowResult:
    """Make B601 `joint` follow the change of a leader angle.

    leader_read() -> float  (degrees, raises on failure)
    Target = start + sign*scale*(leader - leader_neutral), clamped to start ± range_deg,
    slew-limited to max_speed_deg_s. Ctrl+C ends the run normally (joint is disabled).
    """
    bus = arm.bus
    res = FollowResult(trial=uuid.uuid4().hex[:8], joint=joint, config=asdict(cfg))
    rows: list[dict] = []
    touched_timeout = False

    # ---------- read-only preflight ----------
    for j in JOINTS:
        st = arm.read_joint(j, 0.2)
        if st.status != STATUS_DISABLED:
            raise SafetyStop(f"J{j} status {st.status}: every joint must start disabled (0)")
    mode = bus.read_register(joint, REG_CTRL_MODE)
    if mode != MODE_POS_VEL:
        raise SafetyStop(f"J{joint} control mode is {mode}, expected {MODE_POS_VEL} (POS_VEL)")
    old_timeout = int(bus.read_register(joint, REG_TIMEOUT))
    unlimited = cfg.max_speed_deg_s <= 0   # 0 = no software slew limit, drive runs up to VMAX
    drive_speed_rad_s = (arm.limits(joint).vmax_rad_s if unlimited
                         else math.radians(max(1.0, cfg.max_speed_deg_s * 1.5)))
    if arm.limits(joint).vmax_rad_s < drive_speed_rad_s:
        raise SafetyStop("VMAX below requested speed")
    if not 0 < cfg.guard_deg <= MAX_GUARD_DEG:
        raise ValueError(f"guard must be in (0, {MAX_GUARD_DEG}]")
    start = arm._rest_position(joint, cfg.torque_limit_nm, cfg.guard_deg)
    if abs(start) + cfg.range_deg + cfg.tracking_tol_deg > cfg.guard_deg:
        raise SafetyStop(f"start ± range ± tolerance exceeds the ±{cfg.guard_deg:.0f}° guard")
    lo = start - cfg.range_deg if cfg.abs_min_deg is None else max(start - cfg.range_deg, cfg.abs_min_deg)
    hi = start + cfg.range_deg if cfg.abs_max_deg is None else min(start + cfg.range_deg, cfg.abs_max_deg)
    if not lo - 0.5 <= start <= hi + 0.5:
        raise SafetyStop(f"J{joint} start {start:.2f}° is outside the allowed {lo:.2f}..{hi:.2f}°")
    res.start_deg = start
    leader_read()  # fail early if the leader does not answer

    sign = -1.0 if cfg.invert else 1.0
    plan = (f"J{joint} follows white servo {cfg.leader_id} | x{sign*cfg.scale:+.2f} | "
            f"limited to {lo:.1f}..{hi:.1f}° | "
            + (f"NO speed limit (drive VMAX {math.degrees(drive_speed_rad_s):.0f}°/s)" if unlimited
               else f"max {cfg.max_speed_deg_s}°/s")
            + (" | until Ctrl+C" if cfg.duration_s <= 0 else f" | {cfg.duration_s:.0f} s")
            + (" | DRY RUN (silver arm stays disabled)" if cfg.dry_run else ""))
    if confirm is not None and not confirm(plan):
        res.result = "cancelled"
        return res

    log_dir = Path(log_root) / f"follow_J{joint}_{res.trial}"
    log_dir.mkdir(parents=True, exist_ok=False)
    res.log_dir = str(log_dir)
    clock0 = time.perf_counter()

    def log(phase, leader, wanted, cmd, st: JointState | None):
        rows.append(dict(trial=res.trial, phase=phase, t_ms=round((time.perf_counter() - clock0) * 1000, 3),
                         leader_deg=leader, wanted_deg=wanted, command_deg=cmd,
                         measured_deg=None if st is None else st.position_deg,
                         velocity_deg_s=None if st is None else st.velocity_deg_s,
                         torque_nm=None if st is None else st.torque_nm,
                         status=None if st is None else st.status))

    def read_leader():
        try:
            return leader_read()
        except Exception:
            return leader_read()  # one retry, then the exception propagates

    try:
        # ---- leader neutral capture (silver arm still disabled) ----
        report(f"Hold the white arm still for {cfg.neutral_s:.1f} s (waiting up to 15 s) ...")
        vals: list[float] = []
        t_wait = t_n = time.perf_counter()
        while True:
            v = read_leader()
            log("neutral", v, None, None, None)
            if vals and abs(_wrap180(v - vals[0])) > 0.5:
                vals, t_n = [], time.perf_counter()   # moved: restart the still window
            vals.append(v)
            if time.perf_counter() - t_n >= cfg.neutral_s and len(vals) >= 10:
                break
            if time.perf_counter() - t_wait > 15.0:
                raise SafetyStop("White arm did not stay still (±0.5°) for the neutral window within 15 s")
            time.sleep(cfg.cycle_s)
        neutral = sum(vals) / len(vals)
        report(f"White neutral {neutral:.1f}°")
        res.leader_neutral_deg = neutral

        if not cfg.dry_run:
            if old_timeout == 0:
                touched_timeout = True
                bus.write_register(joint, REG_TIMEOUT, SAFE_TIMEOUT_RAW)
            st = arm.read_joint(joint)
            if st.status != STATUS_DISABLED or abs(st.position_deg - start) > 0.1:
                raise SafetyStop("Joint changed before enable")
            res.enable_attempted = True
            bus.pos_vel(joint, math.radians(start), drive_speed_rad_s)
            bus.enable(joint)
            bus.pos_vel(joint, math.radians(start), drive_speed_rad_s)
        report("FOLLOWING - move the white arm. Ctrl+C to stop.")

        cmd = start
        t0 = last = last_print = time.perf_counter()
        while cfg.duration_s <= 0 or time.perf_counter() - t0 < cfg.duration_s:
            leader = read_leader()
            d = _wrap180(leader - neutral)
            if abs(d) < cfg.deadband_deg:
                d = 0.0
            wanted = start + sign * cfg.scale * d
            wanted = min(hi, max(lo, wanted))
            now = time.perf_counter()
            dt, last = now - last, now
            if dt > 0.12:
                raise SafetyStop(f"Control loop stalled ({dt*1000:.0f} ms)")
            if unlimited:
                cmd = wanted
            else:
                lim = cfg.max_speed_deg_s * dt
                cmd += max(-lim, min(lim, wanted - cmd))
            if not cfg.dry_run:
                bus.pos_vel(joint, math.radians(cmd), drive_speed_rad_s)
            st = arm.read_joint(joint)
            log("follow", leader, wanted, cmd, st)
            res.samples += 1
            res.max_abs_torque_nm = max(res.max_abs_torque_nm, abs(st.torque_nm))
            if cfg.dry_run:
                if st.status != STATUS_DISABLED or abs(st.position_deg - start) > 0.3:
                    raise SafetyStop("Silver joint changed during dry run")
            else:
                err = abs(st.position_deg - cmd)
                res.max_tracking_err_deg = max(res.max_tracking_err_deg, err)
                if st.status != STATUS_ENABLED:
                    raise SafetyStop(f"Drive status {st.status} during follow")
                if abs(st.torque_nm) > cfg.torque_limit_nm:
                    raise SafetyStop(f"Torque {st.torque_nm:.3f} Nm exceeded {cfg.torque_limit_nm} Nm")
                if err > cfg.tracking_tol_deg:
                    raise SafetyStop(f"Tracking error {err:.3f}° exceeded {cfg.tracking_tol_deg}°")
            if now - last_print >= 0.5:
                last_print = now
                report(f"{now - t0:5.1f} s | white {d:+7.2f}° | command {cmd - start:+7.2f}° | "
                       f"silver {st.position_deg - start:+7.2f}° | {st.torque_nm:+.2f} Nm")
            time.sleep(cfg.cycle_s)
        res.result = "complete"
    except KeyboardInterrupt:
        res.stopped_by_user = True
        res.result = "complete"
    except Exception as e:  # SafetyStop, DamiaoError, leader read errors
        res.error = f"{type(e).__name__}: {e}"
    finally:
        if res.enable_attempted:
            for _ in range(3):
                try:
                    bus.disable(joint)
                    time.sleep(0.015)
                    a, b = arm.read_joint(joint), arm.read_joint(joint)
                    log("disable", None, None, None, b)
                    if a.status == STATUS_DISABLED and b.status == STATUS_DISABLED:
                        res.disable_confirmed = True
                        res.final_deg = b.position_deg
                        break
                except DamiaoError:
                    pass
            if not res.disable_confirmed:
                res.result = "incomplete"
                res.error += " DISABLE UNCONFIRMED - CUT DRIVE POWER."
        if touched_timeout and (not res.enable_attempted or res.disable_confirmed):
            try:
                bus.write_register(joint, REG_TIMEOUT, old_timeout)
            except DamiaoError:
                res.error += " Original TIMEOUT restore unconfirmed."
        if rows:
            with open(log_dir / "samples.csv", "w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0]))
                w.writeheader()
                w.writerows(rows)
        (log_dir / "summary.json").write_text(json.dumps(asdict(res), indent=2, ensure_ascii=False),
                                              encoding="utf-8")
    return res
