"""Command line entry point.

  uv run python arm.py ports
  uv run python arm.py status            [--port COM5] [--sim]
  uv run python arm.py info  --joint 1   [--port COM5] [--sim]
  uv run python arm.py move  --joint 1 --delta 2 [--speed 2] [--no-return] [--sim]
  uv run python arm.py disable-all       [--port COM5]
  uv run python arm.py leader            [--port COM5]       (white Arm 102, read only)
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

from rebot.b601 import B601Arm, MoveConfig, SafetyStop
from rebot.damiao import JOINTS, REGISTER_NAMES, DamiaoBus, DamiaoError

HERE = Path(__file__).resolve().parent
MAX_DELTA_WITHOUT_FLAG = 10.0
_SIM_BRIDGE = None  # one simulated arm per process, so state carries across steps


def open_bus(args) -> DamiaoBus:
    if args.sim:
        from rebot.sim import FakeBridge

        global _SIM_BRIDGE
        if _SIM_BRIDGE is None:
            print("[SIM] using the simulated B601 (no hardware)")
            _SIM_BRIDGE = FakeBridge()
        return DamiaoBus(_SIM_BRIDGE)
    return DamiaoBus.open(args.port)


def cmd_ports(args):
    from serial.tools import list_ports

    ports = list(list_ports.comports())
    if not ports:
        print("No serial ports found.")
    for p in ports:
        vidpid = f"{p.vid:04X}:{p.pid:04X}" if p.vid is not None else "----:----"
        kind = {"2E88:4603": "  <- B601 Damiao USB-CAN", "1A86:7523": "  <- Arm 102 CH340"}.get(vidpid, "")
        print(f"{p.device:8} {vidpid}  {p.description}{kind}")


def cmd_status(args):
    with open_bus(args) as bus:
        arm = B601Arm(bus)
        print(" J  status   angle[deg]  vel[deg/s]  torque[Nm]  Tmos  Trotor")
        for j, st in zip(JOINTS, arm.read_all()):
            if st is None:
                print(f" {j}  no reply")
            else:
                print(f" {j}  {st.status:>6}  {st.position_deg:11.3f}  {st.velocity_deg_s:10.2f}"
                      f"  {st.torque_nm:10.3f}  {st.t_mos_c:4}  {st.t_rotor_c:6}")
        print("status: 0 = disabled, 1 = enabled, other = fault code")


def cmd_info(args):
    with open_bus(args) as bus:
        for reg, name in REGISTER_NAMES.items():
            try:
                print(f"J{args.joint} {name:9} = {bus.read_register(args.joint, reg)}")
            except DamiaoError as e:
                print(f"J{args.joint} {name:9} : {e}")


def cmd_disable_all(args):
    with open_bus(args) as bus:
        B601Arm(bus).disable_all()
        print("Disable sent to J1..J7.")


def cmd_move(args):
    if abs(args.delta) > MAX_DELTA_WITHOUT_FLAG and not args.allow_large:
        sys.exit(f"|delta| > {MAX_DELTA_WITHOUT_FLAG}° needs --allow-large (check the swept area first).")
    cfg = MoveConfig(delta_deg=args.delta, speed_deg_s=args.speed, accel_s=args.accel,
                     hold_s=args.hold, return_to_start=not args.no_return,
                     tracking_tol_deg=args.tolerance, torque_limit_nm=args.torque_limit, guard_deg=args.guard)

    def confirm(plan: str) -> bool:
        print(plan)
        if args.sim or args.yes:
            return True
        print("Check the swept area and cables, keep people clear, keep the drive power cutoff in reach.")
        return input("Type MOVE to start (Enter cancels): ").strip() == "MOVE"

    with open_bus(args) as bus:
        try:
            res = B601Arm(bus).move_joint(args.joint, cfg, HERE / "runs", confirm)
        except SafetyStop as e:
            sys.exit(f"Preflight refused: {e}")
    print(f"result={res.result} start={res.start_deg} reached={res.reached_deg} final={res.final_deg}")
    print(f"max tracking error {res.max_tracking_err_deg:.3f}° | max |torque| {res.max_abs_torque_nm:.3f} Nm"
          f" | disabled={res.disable_confirmed}")
    if res.error:
        print("error:", res.error)
    if res.log_dir:
        print("log:", res.log_dir)
    if res.result not in ("complete", "cancelled"):
        sys.exit(1)


def cmd_follow(args):
    import contextlib
    import math
    import time

    from rebot.b601 import FollowConfig, follow_joint

    cfg = FollowConfig(leader_id=args.leader_id, scale=args.scale, invert=args.invert,
                       range_deg=args.range, max_speed_deg_s=args.speed, tracking_tol_deg=args.tolerance,
                       torque_limit_nm=args.torque_limit, duration_s=args.seconds, dry_run=args.dry_run, guard_deg=args.guard,
                       abs_min_deg=args.limits[0] if args.limits else None,
                       abs_max_deg=args.limits[1] if args.limits else None)

    def confirm(plan: str) -> bool:
        print(plan)
        if args.sim or args.yes or args.dry_run:
            return True
        print("Check the swept area and cables, keep people clear, keep the drive power cutoff in reach.")
        return input("Type FOLLOW to start (Enter cancels): ").strip() == "FOLLOW"

    with contextlib.ExitStack() as stack:
        if args.sim:
            t0 = time.perf_counter()

            def leader_read():  # still for 1.5 s, then a slow ±10° swing
                t = time.perf_counter() - t0
                return -84.5 + (0.0 if t < 1.5 else 10.0 * math.sin((t - 1.5) * 0.6))
        else:
            from rebot.arm102 import Arm102

            leader = stack.enter_context(Arm102.open(args.leader_port))

            def leader_read():
                r = leader.read_angle(args.leader_id, 0.05)
                if r.status != "ok":
                    raise RuntimeError(f"white servo {args.leader_id}: {r.status}")
                return r.angle_deg
        bus = stack.enter_context(open_bus(args))
        try:
            res = follow_joint(B601Arm(bus), args.joint, leader_read, cfg, HERE / "runs", confirm)
        except SafetyStop as e:
            sys.exit(f"Preflight refused: {e}")
    print(f"result={res.result} samples={res.samples} start={res.start_deg} final={res.final_deg}"
          f" stopped_by_user={res.stopped_by_user}")
    print(f"max tracking error {res.max_tracking_err_deg:.3f}° | max |torque| {res.max_abs_torque_nm:.3f} Nm"
          f" | enabled={res.enable_attempted} disabled={res.disable_confirmed}")
    if res.error:
        print("error:", res.error)
    if res.log_dir:
        print("log:", res.log_dir)
    if res.result not in ("complete", "cancelled"):
        sys.exit(1)


# Gripper, tuned on 2026-12-04 (see README_JA.md):
# white ID 6: closed ~0°, open ~+54° / silver J7: + closes, closed end ~+22°, open ~-272°.
# Every run starts by calibrating the closed end, because the J7 zero is not reliable.
CAL_SPEED_DEG_S = 40.0     # close speed while looking for the end (full stroke ~7 s)
CAL_TORQUE_NM = 0.7        # contact = torque above this while not moving
CAL_MAX_TRAVEL_DEG = 420.0 # full stroke is ~294°; margin for a gripper left over-opened
START_BACKOFF_DEG = 3.0    # start pose = closed end - this (just open, not pressing)
CLOSED_MARGIN_DEG = 1.0    # commands never go closer than this to the closed end
OPEN_LIMIT_DEG = 290.0     # commands never open further than closed end - this
END_OPEN_DEG = 280.0       # at the end the gripper is opened to closed end - this
# Fixed safety net, independent of calibration (a wrong calibration once over-opened it to -371°):
OPEN_ABS_MIN_DEG = -265.0  # never command J7 below this (open side; open end seen ~-272°)
CLOSED_EXPECTED_DEG = (-20.0, 50.0)  # calibration must find the closed end in here (seen +7.6..+22°)


def calibrate_gripper(args) -> float:
    """Close the silver gripper slowly until it touches the closed end; return that angle.

    Leaves the gripper START_BACKOFF_DEG open from the end, disabled.
    """
    j = 7
    with open_bus(args) as bus:
        arm = B601Arm(bus)
        pos = arm.read_joint(j, 0.2).position_deg
        print(f"銀の爪を校正します: {pos:.1f}° から {CAL_SPEED_DEG_S:.0f}°/s でゆっくり閉じ、"
              f"{CAL_TORQUE_NM} Nm を超えて止まった所を「閉じた端」にします。")
        if not args.sim and not getattr(args, "yes", False):
            if input("爪の間に物や指がないことを確認し、Enter で校正（Ctrl+C で中止）: ") != "":
                sys.exit("Cancelled")
        travel = min(CAL_MAX_TRAVEL_DEG, 680.0 - pos)
        cfg = MoveConfig(delta_deg=travel, speed_deg_s=CAL_SPEED_DEG_S, accel_s=0.5, hold_s=0.3,
                         return_to_start=False, tracking_tol_deg=15.0, torque_limit_nm=CAL_TORQUE_NM,
                         guard_deg=700.0, reach_tol_deg=1.0, stall_s=0.4)
        try:
            res = arm.move_joint(j, cfg, HERE / "runs")
        except SafetyStop as e:
            sys.exit(f"Preflight refused: {e}")
        # with stall_s the torque stop fires only when stalled or above 3x the limit: both are contact
        contact = res.result != "complete" and ("Torque" in res.error or "Tracking" in res.error)
        if not contact:
            sys.exit(f"閉じた端が見つかりませんでした: "
                     f"{res.error or res.result} (log: {res.log_dir})")
        if not res.disable_confirmed or res.final_deg is None:
            sys.exit(f"校正後に無効化を確認できませんでした: {res.error} (log: {res.log_dir})")
        closed = res.final_deg
        print(f"  閉じた端 = {closed:.1f}°（{res.error}）")
        lo_c, hi_c = CLOSED_EXPECTED_DEG
        k = turn_offset(closed)
        if k:
            print(f"  （電源投入で J7 の角度が {k:+.0f}° ずれています。閉じた端は {closed - k:.1f}° 相当）")
        if not lo_c <= closed - k <= hi_c:
            sys.exit(f"閉じた端 {closed:.1f}° が想定範囲 {lo_c:.0f}〜{hi_c:.0f}°（±360°の倍数）の外です。"
                     f"校正を誤った可能性があるので中止しました (log: {res.log_dir})")
        time.sleep(0.3)
        pos = arm.read_joint(j, 0.2).position_deg
        cfg = MoveConfig(delta_deg=closed - START_BACKOFF_DEG - pos, speed_deg_s=CAL_SPEED_DEG_S, accel_s=0.3,
                         hold_s=0.3, return_to_start=False, tracking_tol_deg=10.0, torque_limit_nm=1.0,
                         guard_deg=700.0, reach_tol_deg=1.0)
        try:
            res = arm.move_joint(j, cfg, HERE / "runs")
        except SafetyStop as e:
            sys.exit(f"Preflight refused: {e}")
        if res.result != "complete":
            sys.exit(f"開始位置へ移動できませんでした: {res.error} (log: {res.log_dir})")
        print(f"  開始位置 {closed - START_BACKOFF_DEG:.1f}° に置きました。")
        return closed


def turn_offset(closed: float) -> float:
    """J7 reads in whole turns off after a power cycle (seen: +360°). Return that offset."""
    mid = sum(CLOSED_EXPECTED_DEG) / 2
    return 360.0 * round((closed - mid) / 360.0)


def gripper_map(m, closed: float):
    """J7 map for this run, from the calibrated closed end."""
    from dataclasses import replace

    open_min = max(closed - OPEN_LIMIT_DEG, OPEN_ABS_MIN_DEG + turn_offset(closed))
    return replace(m, start_deg=closed - START_BACKOFF_DEG, abs_max_deg=closed - CLOSED_MARGIN_DEG,
                   abs_min_deg=open_min, end_deg=max(closed - END_OPEN_DEG, open_min),
                   range_deg=None, guard_deg=700.0)


def cmd_gripper(args):
    """Only the silver gripper follows the white gripper (other joints stay disabled)."""
    cmd_teleop(argparse.Namespace(port=args.port, leader_port=args.leader_port, sim=args.sim,
                                  seconds=args.seconds, joints=[7], invert=[], range=None,
                                  no_hold=True, dry_run=False, yes=False, remote=args.remote,
                                  net_port=args.net_port, allow=args.allow))


def cmd_teleop(args):
    """Several silver joints follow their white servos at once."""
    import contextlib
    import math
    import time

    from rebot.teleop import build_maps, teleop

    receiver = None
    if getattr(args, "remote", False):
        from rebot.net import LeaderReceiver

        receiver = LeaderReceiver(args.net_port, args.allow)
        import socket
        try:
            ips = [ip for ip in socket.gethostbyname_ex(socket.gethostname())[2] if not ip.startswith("127.")]
        except OSError:
            ips = []
        print(f"この PC の IP: {', '.join(ips) or '不明'}（白いアームの PC の leader-send --to に指定）")
        print(f"白いアームの PC からのデータを UDP {args.net_port} 番で待っています（最大 15 秒）...")
        if not receiver.wait_first(15.0):
            receiver.close()
            sys.exit("白いアームの PC からデータが届きません。送信側（leader-send）の起動、"
                     "送信先 IP、ファイアウォールを確認してください。")
        time.sleep(0.5)
        print(f"  受信中: {receiver.sender[0]} から {receiver.packets} パケット、"
              f"白の角度 " + " ".join(f"{a:.1f}" for a in receiver.angles))
    try:
        _teleop_run(args, receiver)
    finally:
        if receiver:
            print(f"network: {receiver.packets} packets, lost {receiver.lost}, "
                  f"out of order {receiver.out_of_order}, rejected {receiver.rejected}")
            receiver.close()


def _teleop_run(args, receiver):
    import contextlib
    import math
    import time

    from rebot.teleop import build_maps, teleop

    joints = sorted(set(args.joints))
    maps = build_maps(joints, args.invert, args.range, start_check=not args.dry_run,
                      hold_others=not args.no_hold)
    if not args.sim:
        print("銀色アームの可動範囲に人や物がないこと、電源をすぐ切れることを確認してください。")
    if 7 in joints and not args.dry_run:
        closed = calibrate_gripper(args)
        maps = [gripper_map(m, closed) if m.joint == 7 else m for m in maps]

    def confirm(plan: str) -> bool:
        print(plan)
        if args.sim or args.yes or args.dry_run:
            return True
        msg = "白いアームを今の姿勢で持ち"
        if 7 in joints:
            msg += "（爪は閉じきる）"
        try:
            input(msg + "、Enter で開始（Ctrl+C で中止）: ")
        except (KeyboardInterrupt, EOFError):
            print()
            return False
        return True

    with contextlib.ExitStack() as stack:
        if receiver is not None:
            leader_read = receiver.read
        elif args.sim:
            t0 = time.perf_counter()

            def leader_read(sid):
                t = time.perf_counter() - t0
                return 10.0 * sid + (0.0 if t < 1.5 else 8.0 * math.sin((t - 1.5) * (0.5 + 0.1 * sid)))
        else:
            from rebot.arm102 import Arm102

            leader = stack.enter_context(Arm102.open(args.leader_port))

            def leader_read(sid):
                r = leader.read_angle(sid, 0.05)
                if r.status != "ok":
                    raise RuntimeError(f"white servo {sid}: {r.status}")
                return r.angle_deg
        bus = stack.enter_context(open_bus(args))
        try:
            res = teleop(B601Arm(bus), leader_read, maps, args.seconds, HERE / "runs", args.dry_run, confirm)
        except SafetyStop as e:
            sys.exit(f"Preflight refused: {e}")
    print(f"result={res.result} cycles={res.cycles} ({res.cycle_hz:.0f} Hz) returned={res.returned_to_start}"
          f" disabled={res.disable_confirmed} stopped_by_user={res.stopped_by_user}")
    for j in res.joints:
        print(f"  J{j}: start {res.start_deg.get(j, float('nan')):8.2f}  final {res.final_deg.get(j, float('nan')):8.2f}"
              f"  max err {res.max_tracking_err_deg.get(j, 0):6.2f}°  max |tq| {res.max_abs_torque_nm.get(j, 0):5.2f} Nm")
    if res.error:
        print("error:", res.error)
    if res.log_dir:
        print("log:", res.log_dir)
    if res.result not in ("complete", "cancelled"):
        sys.exit(1)


def cmd_leader_send(args):
    """White-arm PC: read the 7 white servos and stream them to the silver-arm PC."""
    import contextlib
    import math

    from rebot.net import LeaderSender

    with contextlib.ExitStack() as stack:
        tx = stack.enter_context(LeaderSender(args.to, args.net_port))
        if args.sim:
            t0 = time.perf_counter()

            def read(sid):
                t = time.perf_counter() - t0
                return 10.0 * sid + (0.0 if t < 10.0 else 8.0 * math.sin((t - 10.0) * (0.5 + 0.1 * sid)))
        else:
            from rebot.arm102 import Arm102

            leader = stack.enter_context(Arm102.open(args.port))

            def read(sid):
                for _ in range(2):                       # one retry, as in local teleop
                    r = leader.read_angle(sid, 0.05)
                    if r.status == "ok":
                        return r.angle_deg
                return None
        print(f"白いアームの角度を {args.to}:{args.net_port} へ送信します（最大 {args.rate:.0f} 回/秒）。"
              "Ctrl+C で停止。")
        period = 1.0 / args.rate
        nxt = last_print = time.perf_counter()
        sent = missing = 0
        try:
            while True:
                angles = [read(sid) for sid in range(7)]
                tx.send(angles)
                sent += 1
                missing += sum(a is None for a in angles)
                now = time.perf_counter()
                if now - last_print >= 1.0:
                    print(f"{sent / (now - last_print):5.1f} Hz | " + " ".join(
                        "   -  " if a is None else f"{a:6.1f}" for a in angles)
                          + (f" | 読めなかった回数 {missing}" if missing else ""))
                    last_print, sent, missing = now, 0, 0
                nxt += period
                delay = nxt - time.perf_counter()
                if delay > 0:
                    time.sleep(delay)
                else:
                    nxt = time.perf_counter()
        except KeyboardInterrupt:
            print("stopped")


def cmd_leader(args):
    from rebot.arm102 import Arm102

    with Arm102.open(args.port) as arm:
        for r in arm.read_all():
            angle = f"{r.angle_deg:8.1f}" if r.angle_deg is not None else "       -"
            print(f"servo {r.servo_id}: {r.status:15} {angle} deg  ({r.query_ms:.1f} ms)")


def main():
    p = argparse.ArgumentParser(description="reBot Arm B601-DM / Arm 102 control")
    sub = p.add_subparsers(dest="cmd", required=True)

    def common(sp):
        sp.add_argument("--port", help="COM port (auto-detected by USB VID/PID if omitted)")
        sp.add_argument("--guard", type=float, default=140.0,
                        help="absolute angle guard ±deg for move/follow (default 140, max 700)")
        sp.add_argument("--sim", action="store_true", help="use the simulator instead of hardware")

    def net_opts(sp):
        sp.add_argument("--remote", action="store_true",
                        help="take white angles from another PC over the network (run leader-send there)")
        sp.add_argument("--net-port", type=int, default=50601, help="UDP port for --remote (default 50601)")
        sp.add_argument("--allow", help="with --remote, accept data only from this IP address")

    sub.add_parser("ports", help="list serial ports").set_defaults(func=cmd_ports)
    sp = sub.add_parser("status", help="read all 7 B601 joints"); common(sp); sp.set_defaults(func=cmd_status)
    sp = sub.add_parser("info", help="read drive registers of one joint"); common(sp)
    sp.add_argument("--joint", type=int, choices=JOINTS, required=True); sp.set_defaults(func=cmd_info)
    sp = sub.add_parser("disable-all", help="send disable to every joint"); common(sp)
    sp.set_defaults(func=cmd_disable_all)
    sp = sub.add_parser("move", help="guarded move of one joint by a relative angle"); common(sp)
    sp.add_argument("--joint", type=int, choices=JOINTS, required=True)
    sp.add_argument("--delta", type=float, required=True, help="relative angle in degrees")
    sp.add_argument("--speed", type=float, default=2.0, help="deg/s (default 2)")
    sp.add_argument("--accel", type=float, default=1.0, help="accel/decel time in s (default 1)")
    sp.add_argument("--hold", type=float, default=1.0, help="hold time at target in s (default 1)")
    sp.add_argument("--no-return", action="store_true", help="stay at the target instead of returning")
    sp.add_argument("--tolerance", type=float, default=1.0, help="tracking error stop, deg (default 1.0)")
    sp.add_argument("--torque-limit", type=float, default=1.0, help="torque stop, Nm (default 1.0)")
    sp.add_argument("--allow-large", action="store_true", help=f"allow |delta| > {MAX_DELTA_WITHOUT_FLAG}°")
    sp.add_argument("--yes", action="store_true", help="skip the typed MOVE confirmation")
    sp.set_defaults(func=cmd_move)
    sp = sub.add_parser("follow", help="silver joint follows a white Arm 102 servo"); common(sp)
    sp.add_argument("--leader-port", help="white Arm 102 COM port (auto-detected if omitted)")
    sp.add_argument("--joint", type=int, choices=JOINTS, default=1, help="silver joint (default 1)")
    sp.add_argument("--leader-id", type=int, choices=range(7), default=0, help="white servo ID (default 0)")
    sp.add_argument("--scale", type=float, default=1.0, help="silver deg per white deg (default 1)")
    sp.add_argument("--invert", action="store_true", help="reverse direction")
    sp.add_argument("--range", type=float, default=20.0, help="silver limited to start ± this, deg (default 20)")
    sp.add_argument("--limits", type=float, nargs=2, metavar=("MIN", "MAX"),
                    help="absolute silver joint limits in deg (applied together with --range)")
    sp.add_argument("--speed", type=float, default=4.0, help="max command speed deg/s (default 4, 0 = no limit)")
    sp.add_argument("--tolerance", type=float, default=4.0, help="tracking error stop, deg (default 4)")
    sp.add_argument("--torque-limit", type=float, default=2.5, help="torque stop, Nm (default 2.5)")
    sp.add_argument("--seconds", type=float, default=30.0, help="run time (default 30, Ctrl+C stops early)")
    sp.add_argument("--dry-run", action="store_true", help="never enable the silver arm; just log")
    sp.add_argument("--yes", action="store_true", help="skip the typed FOLLOW confirmation")
    sp.set_defaults(func=cmd_follow)
    sp = sub.add_parser("gripper", help="silver gripper follows the white gripper (tuned preset)"); common(sp)
    sp.add_argument("--leader-port", help="white Arm 102 COM port (auto-detected if omitted)")
    sp.add_argument("--seconds", type=float, default=0.0, help="run time (default 0 = until Ctrl+C)")
    net_opts(sp)
    sp.set_defaults(func=cmd_gripper)
    sp = sub.add_parser("teleop", help="silver joints follow the white arm (multi-joint)"); common(sp)
    sp.add_argument("--leader-port", help="white Arm 102 COM port (auto-detected if omitted)")
    sp.add_argument("--joints", type=int, nargs="+", choices=JOINTS, default=list(JOINTS),
                    help="silver joints to drive (default 1..7)")
    sp.add_argument("--invert", type=int, nargs="+", choices=JOINTS, default=[],
                    help="reverse these joints (J7 is already reversed by default)")
    sp.add_argument("--range", type=float, default=None, help="override ± range for J1..J6, deg")
    sp.add_argument("--seconds", type=float, default=0.0, help="run time (default 0 = until Ctrl+C)")
    sp.add_argument("--no-hold", action="store_true",
                    help="leave joints not in --joints disabled (default: hold them at their start pose)")
    sp.add_argument("--dry-run", action="store_true", help="never enable; just read and log")
    sp.add_argument("--yes", action="store_true", help="start without waiting for Enter")
    net_opts(sp)
    sp.set_defaults(func=cmd_teleop)
    sp = sub.add_parser("leader-send", help="white-arm PC: send white Arm 102 angles to the silver-arm PC")
    sp.add_argument("--to", required=True, help="IP address (or name) of the silver-arm PC")
    sp.add_argument("--port", help="white Arm 102 COM port (auto-detected if omitted)")
    sp.add_argument("--net-port", type=int, default=50601, help="UDP port (default 50601)")
    sp.add_argument("--rate", type=float, default=50.0, help="max samples per second (default 50)")
    sp.add_argument("--sim", action="store_true", help="send simulated white angles (no Arm 102)")
    sp.set_defaults(func=cmd_leader_send)
    sp = sub.add_parser("leader", help="read white Arm 102 servo angles")
    sp.add_argument("--port"); sp.set_defaults(func=cmd_leader)

    args = p.parse_args()
    try:
        args.func(args)
    except DamiaoError as e:
        sys.exit(f"Error: {e}")


if __name__ == "__main__":
    main()
