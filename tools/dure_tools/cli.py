"""노드 디버그 CLI. 실물 노드와 가상 로봇 모두에 쓴다.

    dure-node state                      # 상태 보기 (하트비트를 보내며)
    dure-node torque-on
    dure-node move 0 0.5 -0.5 0 0 0.8 --duration-ms 1500
    dure-node sine --joint 0 --amp 0.3 --seconds 6
    dure-node estop
    dure-node release
    dure-node torque-off

공통 옵션: --host 127.0.0.1 --port 47100 --robot-id 1
"""

from __future__ import annotations

import argparse
import asyncio
import math
import sys
import time

from dure_tools.node_udp import pb
from dure_tools.node_udp.link import DEFAULT_PORT, NodeLink

DONE_STATUSES = (pb.CMD_STATUS_DONE, pb.CMD_STATUS_FAILED, pb.CMD_STATUS_PREEMPTED)


def fmt_state(s: pb.State) -> str:
    pos = " ".join(f"{p:+.3f}" for p in s.positions)
    return (
        f"{pb.SafetyState.Name(s.safety_state).removeprefix('SAFETY_STATE_'):8s} "
        f"cmd={s.cmd_id}:{pb.CmdStatus.Name(s.cmd_status).removeprefix('CMD_STATUS_'):11s} "
        f"pos=[{pos}]"
    )


def ack_name(result: int) -> str:
    return pb.AckResult.Name(result).removeprefix("ACK_RESULT_")


async def cmd_state(link: NodeLink, args) -> int:
    link.start_heartbeat()
    end = time.monotonic() + args.seconds if args.seconds else math.inf
    while time.monotonic() < end:
        print(fmt_state(await link.wait_state(timeout=1.0)))
        await asyncio.sleep(args.interval)
    return 0


async def cmd_command(link: NodeLink, kind: int) -> int:
    result = await link.command(kind)
    print(f"{pb.CommandKind.Name(kind)} → {ack_name(result)}")
    return 0 if result == pb.ACK_RESULT_OK else 1


async def cmd_move(link: NodeLink, args) -> int:
    link.start_heartbeat()  # MoveTo 진행 중 타임아웃 방지
    cmd_id, result = await link.move_to(args.targets, args.duration_ms)
    print(f"MoveTo cmd_id={cmd_id} → {ack_name(result)}")
    if result != pb.ACK_RESULT_OK:
        return 1
    timeout = args.duration_ms / 1000.0 + 10.0
    state = await link.wait_state(
        lambda s: s.cmd_id == cmd_id and s.cmd_status in DONE_STATUSES, timeout=timeout
    )
    print(fmt_state(state))
    return 0 if state.cmd_status == pb.CMD_STATUS_DONE else 1


async def cmd_sine(link: NodeLink, args) -> int:
    link.heartbeat()  # 노드는 패킷을 받은 뒤부터 State를 보낸다
    base = list((await link.wait_state()).positions)
    period_s = 1.0 / args.rate
    duration_ms = int(period_s * 1500)  # 전송 주기의 약 1.5배
    t0 = time.monotonic()
    while (t := time.monotonic() - t0) < args.seconds:
        targets = list(base)
        targets[args.joint] = base[args.joint] + args.amp * math.sin(2 * math.pi * t / args.period)
        link.stream_setpoint(targets, duration_ms)
        await asyncio.sleep(period_s)
    print(fmt_state(await link.wait_state()))
    return 0


async def cmd_estop(link: NodeLink, args) -> int:
    await link.estop()
    print(fmt_state(await link.wait_state(lambda s: s.safety_state == pb.SAFETY_STATE_ESTOP)))
    return 0


async def run(args) -> int:
    async with NodeLink(args.host, args.port, args.robot_id) as link:
        match args.cmd:
            case "state":
                return await cmd_state(link, args)
            case "torque-on":
                return await cmd_command(link, pb.COMMAND_KIND_TORQUE_ON)
            case "torque-off":
                return await cmd_command(link, pb.COMMAND_KIND_TORQUE_OFF)
            case "release":
                return await cmd_command(link, pb.COMMAND_KIND_ESTOP_RELEASE)
            case "move":
                return await cmd_move(link, args)
            case "sine":
                return await cmd_sine(link, args)
            case "estop":
                return await cmd_estop(link, args)
    return 2


def main() -> None:
    p = argparse.ArgumentParser(prog="dure-node", description="Dure 노드 디버그 CLI")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--robot-id", type=int, default=1)
    sub = p.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("state", help="상태 출력 (하트비트를 보내며)")
    s.add_argument("--seconds", type=float, default=0, help="0이면 Ctrl+C까지")
    s.add_argument("--interval", type=float, default=0.2)

    sub.add_parser("torque-on", help="토크 켜기 (IDLE → ACTIVE)")
    sub.add_parser("torque-off", help="토크 끄기 (→ IDLE)")
    sub.add_parser("release", help="비상정지 해제")
    sub.add_parser("estop", help="비상정지")

    m = sub.add_parser("move", help="MoveTo: 관절 목표 [rad]로 이동")
    m.add_argument("targets", type=float, nargs="+")
    m.add_argument("--duration-ms", type=int, default=1000)

    w = sub.add_parser("sine", help="StreamSetpoint 데모: 관절 하나를 사인파로")
    w.add_argument("--joint", type=int, default=0)
    w.add_argument("--amp", type=float, default=0.3, help="진폭 [rad]")
    w.add_argument("--period", type=float, default=2.0, help="주기 [s]")
    w.add_argument("--seconds", type=float, default=6.0)
    w.add_argument("--rate", type=float, default=50.0, help="전송 주기 [Hz]")

    args = p.parse_args()
    try:
        sys.exit(asyncio.run(run(args)))
    except (TimeoutError, asyncio.TimeoutError) as e:
        print(f"timeout: {e or '노드 응답 없음'}", file=sys.stderr)
        sys.exit(1)
    except KeyboardInterrupt:
        sys.exit(130)


if __name__ == "__main__":
    main()
