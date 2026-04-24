import argparse
import subprocess
import sys
import time

import rerun as rr
import rerun.blueprint as rrb

try:
    from scripts.socketcan_damiao import (
        Control_Mode,
        DM_Motor_Type,
        STATE_CODE_LABELS,
        SocketCanTransport,
        build_control_cmd_frame,
        configure_can_interface,
        decode_feedback,
        ensure_interface_ready,
        parse_mode,
    )
except ImportError:
    from socketcan_damiao import (
        Control_Mode,
        DM_Motor_Type,
        STATE_CODE_LABELS,
        SocketCanTransport,
        build_control_cmd_frame,
        configure_can_interface,
        decode_feedback,
        ensure_interface_ready,
        parse_mode,
    )


DEFAULT_CAN_ID = 0x01
DEFAULT_MST_ID = 0x11
DEFAULT_MOTOR_TYPE = "DM8009"
DEFAULT_INTERFACE = "can0"
ENABLE_CMD = 0xFC
DEFAULT_KEEPALIVE_INTERVAL_MS = 20.0


def build_enable_frame(can_id: int, mode: Control_Mode) -> tuple[int, bytes]:
    frame_id = can_id + mode
    return build_control_cmd_frame(frame_id, ENABLE_CMD)


def build_enable_frames(can_id: int, mode: Control_Mode, all_modes: bool) -> list[tuple[int, bytes]]:
    if all_modes:
        return [
            build_enable_frame(can_id, Control_Mode.MIT_MODE),
            build_enable_frame(can_id, Control_Mode.POS_VEL_MODE),
            build_enable_frame(can_id, Control_Mode.VEL_MODE),
        ]
    return [build_enable_frame(can_id, mode)]


def send_frames(transport: SocketCanTransport, frames: list[tuple[int, bytes]]) -> None:
    for frame_id, payload in frames:
        transport.send(frame_id, payload)


def compute_recv_timeout(keepalive_interval_ms: float) -> float:
    if keepalive_interval_ms <= 0:
        return 0.1
    return min(0.1, max(0.001, keepalive_interval_ms / 2000.0))


def maybe_send_keepalive(
    transport: SocketCanTransport,
    frames: list[tuple[int, bytes]],
    keepalive_interval_seconds: float | None,
    next_keepalive_at: float | None,
    now: float,
) -> float | None:
    if keepalive_interval_seconds is None or next_keepalive_at is None or now < next_keepalive_at:
        return next_keepalive_at

    send_frames(transport, frames)
    return now + keepalive_interval_seconds


def build_feedback_views(base_path: str) -> list:
    return [
        rrb.TimeSeriesView(origin="/", contents=[f"{base_path}/position"], name="Position"),
        rrb.TimeSeriesView(origin="/", contents=[f"{base_path}/velocity"], name="Velocity"),
        rrb.TimeSeriesView(origin="/", contents=[f"{base_path}/torque"], name="Torque"),
        rrb.TimeSeriesView(origin="/", contents=[f"{base_path}/state_code"], name="State Code"),
        rrb.TimeSeriesView(
            origin="/",
            contents=[f"{base_path}/mos_temp", f"{base_path}/rotor_temp"],
            name="Temperatures",
        ),
        rrb.TextLogView(origin=f"{base_path}/events", name="Motor Events"),
    ]


def build_rerun_blueprint(base_path: str) -> rrb.Blueprint:
    return rrb.Blueprint(
        rrb.Vertical(contents=build_feedback_views(base_path)),
        collapse_panels=True,
    )


def setup_rerun(base_path: str, application_id: str):
    rr.init(application_id, spawn=True, default_blueprint=build_rerun_blueprint(base_path))
    rr.log(f"{base_path}/position", rr.SeriesLines(colors=[[255, 99, 71]], names=["position"], widths=[2]), static=True)
    rr.log(f"{base_path}/velocity", rr.SeriesLines(colors=[[30, 144, 255]], names=["velocity"], widths=[2]), static=True)
    rr.log(f"{base_path}/torque", rr.SeriesLines(colors=[[60, 179, 113]], names=["torque"], widths=[2]), static=True)
    rr.log(f"{base_path}/state_code", rr.SeriesLines(colors=[[255, 215, 0]], names=["state_code"], widths=[2]), static=True)
    rr.log(f"{base_path}/mos_temp", rr.SeriesLines(colors=[[255, 140, 0]], names=["mos_temp"], widths=[2]), static=True)
    rr.log(f"{base_path}/rotor_temp", rr.SeriesLines(colors=[[220, 20, 60]], names=["rotor_temp"], widths=[2]), static=True)


def log_feedback_to_rerun(base_path: str, elapsed_seconds: float, feedback):
    rr.set_time("feedback_time", duration=elapsed_seconds)
    rr.log(f"{base_path}/position", rr.Scalars([feedback.position]))
    rr.log(f"{base_path}/velocity", rr.Scalars([feedback.velocity]))
    rr.log(f"{base_path}/torque", rr.Scalars([feedback.torque]))
    rr.log(f"{base_path}/state_code", rr.Scalars([feedback.state_code]))
    rr.log(f"{base_path}/mos_temp", rr.Scalars([feedback.mos_temp]))
    rr.log(f"{base_path}/rotor_temp", rr.Scalars([feedback.rotor_temp]))
    state_label = STATE_CODE_LABELS.get(feedback.state_code, f"unknown_{feedback.state_code:X}")
    rr.log(
        f"{base_path}/events",
        rr.TextLog(
            (
                f"state={state_label} controller_id=0x{feedback.controller_id:02X} "
                f"pos={feedback.position:.4f} vel={feedback.velocity:.4f} "
                f"tau={feedback.torque:.4f} mos_temp={feedback.mos_temp:.1f} "
                f"rotor_temp={feedback.rotor_temp:.1f}"
            ),
            level="INFO",
        ),
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="仅向 DM8009 id=0x01 电机发送使能命令（绕过 usb_class，直接走 SocketCAN）"
    )
    parser.add_argument("--mst-id", type=lambda value: int(value, 0), default=DEFAULT_MST_ID, help="反馈帧 ID，默认 0x11")
    parser.add_argument(
        "--mode",
        default="mit",
        choices=["mit", "pos-vel", "vel", "pos-force"],
        help="当前电机控制模式。默认 mit，对应帧 ID=ID",
    )
    parser.add_argument(
        "--all-modes",
        action="store_true",
        help="模式不确定时，依次向 MIT/POS_VEL/VEL 三种帧 ID 发送使能",
    )
    parser.add_argument("--count", type=int, default=5, help="重复发送次数，默认 5 次")
    parser.add_argument("--interval-ms", type=float, default=2.0, help="每次发送间隔，默认 2ms")
    parser.add_argument("--nom-bitrate", type=int, default=1000000, help="CAN 仲裁域波特率")
    parser.add_argument("--data-bitrate", type=int, default=5000000, help="CAN FD 数据域波特率")
    parser.add_argument("--configure-interface", action="store_true", help="启动前尝试配置并拉起接口")
    parser.add_argument("--listen-duration", type=float, default=10.0, help="发送使能后继续监听反馈的时长，默认 10 秒")
    parser.add_argument(
        "--keepalive-interval-ms",
        type=float,
        default=DEFAULT_KEEPALIVE_INTERVAL_MS,
        help="监听期间周期性重发使能帧，防止通信超时退出使能；<=0 表示关闭，默认 20ms",
    )
    parser.add_argument("--dry-run", action="store_true", help="只打印将要发送的帧，不真正发包")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)

    if args.configure_interface:
        configure_can_interface(DEFAULT_INTERFACE, args.nom_bitrate, args.data_bitrate)

    if not args.dry_run:
        ensure_interface_ready(DEFAULT_INTERFACE, args.nom_bitrate, args.data_bitrate)

    selected_mode = parse_mode(args.mode)
    frames = build_enable_frames(DEFAULT_CAN_ID, selected_mode, args.all_modes)
    base_path = f"/motor/dm8009_id_{DEFAULT_CAN_ID:02X}"

    print(
        f"target_motor={DEFAULT_MOTOR_TYPE} can_id=0x{DEFAULT_CAN_ID:02X} "
        f"mst_id=0x{args.mst_id:02X} interface={DEFAULT_INTERFACE} "
        f"nominal_bitrate={args.nom_bitrate} data_bitrate={args.data_bitrate} frame_type=canfd_brs "
        f"keepalive_interval_ms={args.keepalive_interval_ms}"
    )
    for frame_id, payload in frames:
        print(f"enable_frame id=0x{frame_id:03X} data={payload.hex()}")

    if args.dry_run:
        return 0

    setup_rerun(base_path, application_id="dm8009_enable_feedback")
    transport = SocketCanTransport(DEFAULT_INTERFACE)
    start_time = time.monotonic()
    keepalive_interval_seconds = args.keepalive_interval_ms / 1000.0 if args.keepalive_interval_ms > 0 else None
    next_keepalive_at = start_time + keepalive_interval_seconds if keepalive_interval_seconds is not None else None
    recv_timeout = compute_recv_timeout(args.keepalive_interval_ms)
    last_state_code = None
    try:
        for _ in range(args.count):
            send_frames(transport, frames)
            time.sleep(args.interval_ms / 1000.0)

        listen_until = time.monotonic() + args.listen_duration
        while time.monotonic() < listen_until:
            now = time.monotonic()
            next_keepalive_at = maybe_send_keepalive(
                transport,
                frames,
                keepalive_interval_seconds,
                next_keepalive_at,
                now,
            )

            packet = transport.recv(timeout=recv_timeout)
            if packet is None:
                continue

            can_id, payload = packet
            if can_id != args.mst_id:
                continue

            feedback = decode_feedback(payload, DM_Motor_Type[DEFAULT_MOTOR_TYPE])
            log_feedback_to_rerun(base_path, time.monotonic() - start_time, feedback)

            state_label = STATE_CODE_LABELS.get(feedback.state_code, f"unknown_{feedback.state_code:X}")
            if feedback.state_code != last_state_code:
                print(f"feedback_state={state_label} controller_id=0x{feedback.controller_id:02X}")
                last_state_code = feedback.state_code

            print(
                f"feedback pos={feedback.position:.4f} vel={feedback.velocity:.4f} "
                f"tau={feedback.torque:.4f} mos={feedback.mos_temp:.1f} rotor={feedback.rotor_temp:.1f}"
            )
    finally:
        transport.close()

    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        raise SystemExit(1) from None
    except subprocess.CalledProcessError as exc:
        print(f"命令执行失败: {' '.join(exc.cmd)}", file=sys.stderr)
        raise SystemExit(exc.returncode) from None
