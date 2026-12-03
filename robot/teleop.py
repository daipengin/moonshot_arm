"""Multi-joint teleoperation: white Arm 102 servos drive silver B601 joints.

Each silver joint follows the CHANGE of its white servo since a still "neutral" pose:
    target_j = start_j + sign_j * scale_j * (white_j - neutral_j)
clamped to start_j ± range_j (and optional absolute limits), slew-limited per joint.

Stopping:
  * normal end (time up / Ctrl+C) and torque / tracking / white-jump stops: every joint ramps back
    to its start pose, then is disabled, so J2/J3 are not dropped from a raised pose. While
    returning the torque stop is 95% of TMAX; above it the joint holds in place, and only after
    1 s of overload are the joints disabled
  * drive fault status or communication error: every joint is disabled immediately
White servo angles are unwrapped (they jump at ±180°), so crossing that boundary is continuous.
"""

from __future__ import annotations

import csv
import json
import math
import time
import uuid
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path

from .b601 import ENCODER_GUARD_DEG, SAFE_TIMEOUT_RAW, B601Arm, SafetyStop, _wrap180
from .damiao import (
    JOINTS, MODE_POS_VEL, REG_CTRL_MODE, REG_TIMEOUT, STATUS_DISABLED, STATUS_ENABLED, DamiaoError,
)


class SoftFault(SafetyStop):
    """Torque/tracking stop: the arm is still controllable, so it is lowered back before disabling."""


@dataclass
class JointMap:
    joint: int                      # silver joint 1..7
    leader_id: int                  # white servo 0..6
    sign: float = 1.0
    scale: float = 1.0
    range_deg: float | None = 15.0  # relative clamp around the start pose (None = no limit)
    abs_min_deg: float | None = None
    abs_max_deg: float | None = None
    max_speed_deg_s: float = 30.0   # 0 = no software slew limit
    tracking_tol_deg: float = 15.0
    torque_limit_nm: float = 1.5
    return_speed_deg_s: float = 15.0
    guard_deg: float = ENCODER_GUARD_DEG
    start_deg: float | None = None  # if set, joint must already be within ±1° of this
    hold: bool = False              # enabled and held at its start pose; does not follow the white arm
    end_deg: float | None = None    # where the joint goes at the end (default: back to its start)
    grip_sign: float = 0.0          # gripper: closing direction (+1/-1). Closing torque above
                                    # torque_limit_nm does not stop anything; the joint just stops
                                    # closing further (grips with about that force)


NO_LIMIT = None          # range_deg=None: no relative range (only the ±guard_deg encoder guard)
NO_TRACKING = 1e6       # tracking stop effectively off (commands jump when speed is unlimited)
MAX_WHITE_STEP_DEG = 45.0     # a hand-moved servo cannot move this far between two samples
RETURN_TORQUE_FRACTION = 0.95 # torque stop while returning = 95% of the drive's TMAX
RETURN_OVERLOAD_S = 1.0       # hold that long before giving up and disabling
GRIP_RELEASE_DEG_S = 100.0    # gripper over its torque limit: back the command off this fast
GRIP_SQUEEZE_DEG_S = 20.0     # below 80% of the limit: creep the command closed again this fast
GRIP_MAX_LEAD_DEG = 10.0      # on first contact, jump the command back to at most this past the jaw
GRIP_FAULT_FRACTION = 0.9     # closing torque still stops everything above 90% of TMAX ...
GRIP_FAULT_S = 0.5            # ... if it lasts this long (a short spike on contact is fine)

# Defaults (2026-12-04). Directions verified: J1, J2, J6, J7 reversed; J3, J4, J5 same as white.
# Angle ranges and speed limits removed at the operator's request; protection is the torque stop
# (then a slow return to the start pose) plus the encoder guard.
# Notes kept from testing:
#   * low drive position gain: J2/J3 need a large position error to lift (J3 ~9° -> 10 Nm)
#   * mechanical ends seen at J2 ~+1.3°, J3 ~+4.9°, gripper J7 closed ~+22° (open ~-272°)
#   * J4/J5 needed >1.5 Nm and >3 Nm on fast moves
DEFAULT_MAP: dict[int, JointMap] = {
    1: JointMap(1, 0, sign=-1.0, range_deg=NO_LIMIT, max_speed_deg_s=0.0, tracking_tol_deg=NO_TRACKING,
                torque_limit_nm=3.0),
    2: JointMap(2, 1, sign=-1.0, range_deg=NO_LIMIT, max_speed_deg_s=0.0, tracking_tol_deg=NO_TRACKING,
                torque_limit_nm=20.0),
    3: JointMap(3, 2, range_deg=NO_LIMIT, max_speed_deg_s=0.0, tracking_tol_deg=NO_TRACKING,
                torque_limit_nm=20.0),
    4: JointMap(4, 3, range_deg=NO_LIMIT, max_speed_deg_s=0.0, tracking_tol_deg=NO_TRACKING,
                torque_limit_nm=5.0),
    5: JointMap(5, 4, range_deg=NO_LIMIT, max_speed_deg_s=0.0, tracking_tol_deg=NO_TRACKING,
                torque_limit_nm=5.0),
    6: JointMap(6, 5, sign=-1.0, range_deg=NO_LIMIT, max_speed_deg_s=0.0, tracking_tol_deg=NO_TRACKING,
                torque_limit_nm=3.0),
    7: JointMap(7, 6, sign=-1.0, scale=5.3, range_deg=NO_LIMIT, max_speed_deg_s=0.0,
                tracking_tol_deg=NO_TRACKING, torque_limit_nm=2.0, grip_sign=1.0,
                return_speed_deg_s=150.0, guard_deg=700.0, start_deg=15.0),
}


@dataclass
class TeleopResult:
    trial: str
    joints: list[int]
    result: str = "incomplete"
    start_deg: dict = field(default_factory=dict)
    final_deg: dict = field(default_factory=dict)
    cycles: int = 0
    cycle_hz: float = 0.0
    max_tracking_err_deg: dict = field(default_factory=dict)
    max_abs_torque_nm: dict = field(default_factory=dict)
    returned_to_start: bool = False
    enable_attempted: bool = False
    disable_confirmed: bool = False
    stopped_by_user: bool = False
    error: str = ""
    log_dir: str = ""
    config: dict = field(default_factory=dict)


def teleop(arm: B601Arm, leader_read, maps: list[JointMap], duration_s: float,
           log_root: str | Path = "runs", dry_run: bool = False, confirm=None, report=print) -> TeleopResult:
    """leader_read(servo_id) -> degrees (raises on failure)."""
    bus = arm.bus
    js = [m.joint for m in maps]
    fmaps = [m for m in maps if not m.hold]          # joints that follow the white arm
    fjs = [m.joint for m in fmaps]
    if not fmaps:
        raise ValueError("at least one joint must follow the white arm")
    res = TeleopResult(trial=uuid.uuid4().hex[:8], joints=js,
                       config={"maps": [asdict(m) for m in maps], "duration_s": duration_s, "dry_run": dry_run})
    rows: list[dict] = []
    old_timeouts: dict[int, int] = {}
    touched: list[int] = []
    drive_speed: dict[int, float] = {}
    lo: dict[int, float] = {}
    hi: dict[int, float] = {}

    # ---------------- read-only preflight ----------------
    for j in JOINTS:
        if arm.read_joint(j, 0.2).status != STATUS_DISABLED:
            raise SafetyStop(f"J{j} must start disabled (status 0)")
    for m in maps:
        if bus.read_register(m.joint, REG_CTRL_MODE) != MODE_POS_VEL:
            raise SafetyStop(f"J{m.joint} is not in POS_VEL mode")
        old_timeouts[m.joint] = int(bus.read_register(m.joint, REG_TIMEOUT))
        vmax = arm.limits(m.joint).vmax_rad_s
        drive_speed[m.joint] = vmax if m.max_speed_deg_s <= 0 else min(
            vmax, math.radians(max(1.0, m.max_speed_deg_s * 1.5, m.return_speed_deg_s * 1.5)))
        s = arm._rest_position(m.joint, m.torque_limit_nm, m.guard_deg)
        if m.hold:
            m.range_deg, m.abs_min_deg, m.abs_max_deg = 0.0, None, None
        if m.start_deg is not None and abs(s - m.start_deg) > 1.0:
            raise SafetyStop(f"J{m.joint} must start at {m.start_deg:.1f}° (now {s:.1f}°)")
        r_lo = -m.guard_deg if m.range_deg is None else max(-m.guard_deg, s - m.range_deg)
        r_hi = m.guard_deg if m.range_deg is None else min(m.guard_deg, s + m.range_deg)
        lo[m.joint] = r_lo if m.abs_min_deg is None else max(r_lo, m.abs_min_deg)
        hi[m.joint] = r_hi if m.abs_max_deg is None else min(r_hi, m.abs_max_deg)
        if not lo[m.joint] - 0.5 <= s <= hi[m.joint] + 0.5:
            raise SafetyStop(f"J{m.joint} start {s:.1f}° outside {lo[m.joint]:.1f}..{hi[m.joint]:.1f}°")
        if max(abs(lo[m.joint]), abs(hi[m.joint])) > m.guard_deg:
            raise SafetyStop(f"J{m.joint} range exceeds ±{m.guard_deg:.0f}° guard")
        res.start_deg[m.joint] = s
        res.max_tracking_err_deg[m.joint] = 0.0
        res.max_abs_torque_nm[m.joint] = 0.0
        if not m.hold:
            leader_read(m.leader_id)
    start = dict(res.start_deg)

    plan = "\n".join(
        (f"  J{m.joint} HOLD at {start[m.joint]:.1f}° | stop at {m.torque_limit_nm} Nm / moved {m.tracking_tol_deg}°"
         if m.hold else
         f"  J{m.joint} <- white {m.leader_id} | x{m.sign*m.scale:+.2f} | {lo[m.joint]:.1f}..{hi[m.joint]:.1f}° | "
         + ("no speed limit" if m.max_speed_deg_s <= 0 else f"{m.max_speed_deg_s:.0f}°/s")
         + f" | stop at {m.torque_limit_nm} Nm" + ("" if m.tracking_tol_deg >= NO_TRACKING else f" / {m.tracking_tol_deg}°")) for m in maps)
    plan = f"Teleop {'until Ctrl+C' if duration_s <= 0 else f'{duration_s:.0f} s'}{' DRY RUN (silver stays disabled)' if dry_run else ''}:\n{plan}"
    if confirm is not None and not confirm(plan):
        res.result = "cancelled"
        return res

    log_dir = Path(log_root) / f"teleop_{res.trial}"
    log_dir.mkdir(parents=True, exist_ok=False)
    res.log_dir = str(log_dir)
    clock0 = time.perf_counter()

    def read_leader(sid):
        try:
            return leader_read(sid)
        except Exception:
            return leader_read(sid)

    def log(phase, white, cmd, sts):
        row = {"trial": res.trial, "phase": phase, "t_ms": round((time.perf_counter() - clock0) * 1000, 3)}
        for m in maps:
            j = m.joint
            st = sts.get(j)
            if not m.hold:
                row[f"w{m.leader_id}_deg"] = white.get(j)
            row[f"j{j}_cmd_deg"] = cmd.get(j)
            row[f"j{j}_deg"] = None if st is None else round(st.position_deg, 4)
            row[f"j{j}_nm"] = None if st is None else round(st.torque_nm, 4)
            row[f"j{j}_status"] = None if st is None else st.status
        rows.append(row)

    def check(j, st, cmd_j, m, track=True, torque_limit=None):
        tl = m.torque_limit_nm if torque_limit is None else torque_limit
        if torque_limit is None and m.grip_sign and not m.hold and m.grip_sign * st.torque_nm > 0:
            # gripping is not a fault; only a closing torque near TMAX that lasts GRIP_FAULT_S is
            gl = GRIP_FAULT_FRACTION * arm.limits(j).tmax_nm
            if abs(st.torque_nm) > gl:
                since = grip_over.setdefault(j, time.perf_counter())
                if time.perf_counter() - since > GRIP_FAULT_S:
                    raise SoftFault(f"J{j} gripping torque {st.torque_nm:.2f} Nm > {gl:.1f} Nm "
                                    f"for {GRIP_FAULT_S} s")
            else:
                grip_over.pop(j, None)
            tl = float("inf")
        res.max_abs_torque_nm[j] = max(res.max_abs_torque_nm[j], abs(st.torque_nm))
        if st.status != STATUS_ENABLED:
            raise SafetyStop(f"J{j} drive status {st.status}")
        if abs(st.torque_nm) > tl:
            raise SoftFault(f"J{j} torque {st.torque_nm:.2f} Nm > {tl:.1f} Nm")
        if track:
            err = abs(st.position_deg - cmd_j)
            res.max_tracking_err_deg[j] = max(res.max_tracking_err_deg[j], err)
            if err > m.tracking_tol_deg:
                raise SoftFault(f"J{j} tracking error {err:.1f}° > {m.tracking_tol_deg}°")

    cmd = dict(start)
    grip_cap: dict[int, float] = {}   # gripper: furthest-closed command allowed now
    prev: dict = {}
    grip_over: dict[int, float] = {}
    fault = False
    follow_t0 = None
    soft_error = ""
    try:
        # ---------------- neutral capture (silver still disabled) ----------------
        report("Hold the white arm still for 1 s (waiting up to 15 s) ...")
        first: dict[int, float] = {}
        acc: dict[int, list[float]] = {j: [] for j in fjs}
        t_wait = t_n = time.perf_counter()
        while True:
            white = {m.joint: read_leader(m.leader_id) for m in fmaps}
            log("neutral", white, {}, {})
            if first and any(abs(_wrap180(white[j] - first[j])) > 0.5 for j in fjs):
                first = {}
            if not first:
                first, t_n = dict(white), time.perf_counter()
                acc = {j: [] for j in fjs}
            for j in fjs:
                acc[j].append(white[j])
            if time.perf_counter() - t_n >= 1.0 and len(acc[fjs[0]]) >= 10:
                break
            if time.perf_counter() - t_wait > 15.0:
                raise SafetyStop("White arm did not stay still (±0.5°) for 1 s within 15 s")
        # circular mean around the first sample, so a neutral near ±180° is not averaged to 0
        neutral = {j: v[0] + sum(_wrap180(x - v[0]) for x in v) / len(v) for j, v in acc.items()}
        last_raw = {j: acc[j][-1] for j in fjs}
        unwrapped = {j: neutral[j] + _wrap180(last_raw[j] - neutral[j]) for j in fjs}

        # ---------------- enable ----------------
        if not dry_run:
            for m in maps:
                if old_timeouts[m.joint] == 0:
                    touched.append(m.joint)
                    bus.write_register(m.joint, REG_TIMEOUT, SAFE_TIMEOUT_RAW)
            for m in maps:
                st = arm.read_joint(m.joint)
                if st.status != STATUS_DISABLED or abs(st.position_deg - start[m.joint]) > 0.2:
                    raise SafetyStop(f"J{m.joint} changed before enable")
            res.enable_attempted = True
            for m in maps:
                bus.pos_vel(m.joint, math.radians(start[m.joint]), drive_speed[m.joint])
                bus.enable(m.joint)
                bus.pos_vel(m.joint, math.radians(start[m.joint]), drive_speed[m.joint])
        report("TELEOP running - move the white arm. Ctrl+C stops (arm returns to start, then disables).")

        # ---------------- follow ----------------
        t0 = last = last_print = time.perf_counter()
        follow_t0 = t0
        try:
            while duration_s <= 0 or time.perf_counter() - t0 < duration_s:
                white = {m.joint: read_leader(m.leader_id) for m in fmaps}
                for j in fjs:
                    step = _wrap180(white[j] - last_raw[j])   # white servos wrap at ±180°
                    if abs(step) > MAX_WHITE_STEP_DEG:
                        raise SoftFault(f"white servo for J{j} jumped {step:+.1f}° in one sample")
                    unwrapped[j] += step
                    last_raw[j] = white[j]
                now = time.perf_counter()
                dt, last = now - last, now
                if dt > 0.15:
                    raise SafetyStop(f"Control loop stalled ({dt*1000:.0f} ms)")
                sts = {}
                for m in maps:
                    j = m.joint
                    if m.hold:
                        want = start[j]
                    else:
                        d = unwrapped[j] - neutral[j]
                        if abs(d) < 0.2:
                            d = 0.0
                        want = min(hi[j], max(lo[j], start[j] + m.sign * m.scale * d))
                        if m.grip_sign and j in prev and not dry_run:
                            g, cap = m.grip_sign, grip_cap.get(j)
                            tq = g * prev[j].torque_nm
                            if tq > m.torque_limit_nm:          # squeezing too hard: back off
                                base = cmd[j] if cap is None else cap
                                if g * (base - prev[j].position_deg) > GRIP_MAX_LEAD_DEG:
                                    base = prev[j].position_deg + g * GRIP_MAX_LEAD_DEG
                                cap = base - g * GRIP_RELEASE_DEG_S * dt
                            elif cap is not None:
                                if g * (want - prev[j].position_deg) < -2.0:
                                    cap = None                  # white opened: let go
                                elif tq < 0.8 * m.torque_limit_nm:
                                    cap += g * GRIP_SQUEEZE_DEG_S * dt
                            if cap is None:
                                grip_cap.pop(j, None)
                            else:
                                grip_cap[j] = cap
                                if g * (want - cap) > 0:
                                    want = cap
                    if m.max_speed_deg_s <= 0:
                        cmd[j] = want
                    else:
                        lim = m.max_speed_deg_s * dt
                        cmd[j] += max(-lim, min(lim, want - cmd[j]))
                    if not dry_run:
                        bus.pos_vel(j, math.radians(cmd[j]), drive_speed[j])
                    sts[j] = arm.read_joint(j)
                log("follow", white, cmd, sts)
                prev = sts
                res.cycles += 1
                for m in maps:
                    st = sts[m.joint]
                    if dry_run:
                        if st.status != STATUS_DISABLED or abs(st.position_deg - start[m.joint]) > 0.5:
                            raise SafetyStop(f"J{m.joint} changed during dry run")
                    else:
                        check(m.joint, st, cmd[m.joint], m)
                if now - last_print >= 0.5:
                    last_print = now
                    report(f"{now-t0:5.1f}s " + " ".join(
                        f"J{j}{(cmd[j] if dry_run else sts[j].position_deg)-start[j]:+6.1f}"
                        + ("(grip)" if j in grip_cap else "") for j in js))
        except KeyboardInterrupt:
            res.stopped_by_user = True
        except SoftFault as e:
            if dry_run:
                raise
            soft_error = str(e)
            report(f"STOP: {soft_error} - lowering back to the start pose, then disabling.")
            for j in js:
                cmd[j] = arm.read_joint(j).position_deg   # continue from where the arm really is

        # ---------------- controlled return (normal end and torque/tracking stop) ----------------
        if not dry_run:
            report("Returning to the start pose ...")
            last = time.perf_counter()
            t_r = last
            over_since: dict[int, float] = {}
            goal = {m.joint: start[m.joint] if m.end_deg is None else m.end_deg for m in maps}
            while True:
                now = time.perf_counter()
                dt, last = now - last, now
                done = True
                sts = {}
                for m in maps:
                    j = m.joint
                    lim = m.return_speed_deg_s * dt
                    cmd[j] += max(-lim, min(lim, goal[j] - cmd[j]))
                    bus.pos_vel(j, math.radians(cmd[j]), drive_speed[j])
                    sts[j] = arm.read_joint(j)
                    if sts[j].status != STATUS_ENABLED:
                        raise SafetyStop(f"J{j} drive status {sts[j].status} while returning")
                    tl = max(m.torque_limit_nm, RETURN_TORQUE_FRACTION * arm.limits(j).tmax_nm)
                    if abs(sts[j].torque_nm) > tl:
                        # do not drop the arm: hold where it is and wait for the load to settle
                        over_since.setdefault(j, now)
                        cmd[j] = sts[j].position_deg
                        if now - over_since[j] > RETURN_OVERLOAD_S:
                            raise SafetyStop(f"J{j} torque {sts[j].torque_nm:.1f} Nm > {tl:.1f} Nm "
                                             f"for {RETURN_OVERLOAD_S:.0f} s while returning")
                    else:
                        over_since.pop(j, None)
                    if abs(cmd[j] - goal[j]) > 1e-6 or abs(sts[j].position_deg - goal[j]) > 1.0:
                        done = False
                log("return", {}, cmd, sts)
                if done:
                    res.returned_to_start = True
                    break
                if now - t_r > 30.0:
                    raise SafetyStop("Did not return to the start pose within 30 s")
                time.sleep(0.005)
        if soft_error:
            res.error = soft_error + " (lowered back to start, then disabled)"
        else:
            res.result = "complete"
    except KeyboardInterrupt:
        res.stopped_by_user = True
        res.error = "Interrupted during neutral capture or return - disabled immediately."
    except Exception as e:
        fault = True
        res.error = f"{type(e).__name__}: {e}"
    finally:
        if follow_t0 is not None and res.cycles:
            res.cycle_hz = res.cycles / max(1e-6, time.perf_counter() - follow_t0)
        if res.enable_attempted:
            if fault:
                report("FAULT - disabling all joints now. Support the arm.")
            ok = True
            for m in maps:
                off = False
                for _ in range(3):
                    try:
                        bus.disable(m.joint)
                        time.sleep(0.01)
                        st = arm.read_joint(m.joint)
                        if st.status == STATUS_DISABLED:
                            off = True
                            res.final_deg[m.joint] = st.position_deg
                            break
                    except DamiaoError:
                        pass
                ok = ok and off
            res.disable_confirmed = ok
            if not ok:
                res.result = "incomplete"
                res.error += " DISABLE UNCONFIRMED - CUT DRIVE POWER."
        for j in touched:
            if not res.enable_attempted or res.disable_confirmed:
                try:
                    bus.write_register(j, REG_TIMEOUT, old_timeouts[j])
                except DamiaoError:
                    res.error += f" J{j} TIMEOUT restore unconfirmed."
        if rows:
            keys = list(dict.fromkeys(k for r in rows for k in r))
            with open(log_dir / "samples.csv", "w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=keys)
                w.writeheader()
                w.writerows(rows)
        (log_dir / "summary.json").write_text(json.dumps(asdict(res), indent=2, ensure_ascii=False),
                                              encoding="utf-8")
    return res


def build_maps(joints: list[int], invert: list[int] | None = None, range_deg: float | None = None,
               start_check: bool = True, hold_others: bool = False) -> list[JointMap]:
    """Maps for the following joints, plus (hold_others) every other joint held at its start pose."""
    out = []
    for j in joints:
        m = DEFAULT_MAP[j]
        if invert and j in invert:
            m = replace(m, sign=-m.sign)
        if range_deg is not None and j != 7:
            m = replace(m, range_deg=range_deg)
        if not start_check:
            m = replace(m, start_deg=None)
        out.append(m)
    if hold_others:
        for j in JOINTS:
            if j not in joints:
                out.append(replace(DEFAULT_MAP[j], hold=True, start_deg=None, tracking_tol_deg=20.0))
        out.sort(key=lambda m: m.joint)
    return out
