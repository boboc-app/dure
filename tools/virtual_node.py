#!/usr/bin/env python3
"""가상 로봇 노드. 로봇 노드(펌웨어) 자리에서 노드 UDP 프로토콜로 제어 서버와 주고받는다.

지금은 제어 서버의 노드 링크를 확인하는 데 필요한 만큼만 한다.
- 받은 데이터그램을 펌웨어와 같은 순서로 검사하고 결과별로 센다
- 유효한 패킷을 받으면 그 출발 주소를 기억해, 그리로 State를 주기적으로 보낸다
- EStop을 받으면 안전 상태를 ESTOP으로 고정한다
- Command를 받으면 적용하고 Ack를 보낸다. 같은 cmd_id가 또 오면 재전송으로 보고, 다시 적용하지 않고 Ack만 다시 보낸다.
  ESTOP_RELEASE는 ESTOP을 풀어 IDLE로 돌린다. 토크는 흉내 내지 않는다 (TORQUE_ON·OFF는 OK만 답한다)
나머지 명령(MoveTo, StreamSetpoint)은 받아서 세기만 한다. 관절은 움직이지 않고 안전 상태는 IDLE에서 시작한다.
"""

from __future__ import annotations

import argparse
import select
import socket
import sys
import time
from collections import Counter

from node_packet import DEFAULT_PORT, MAX_DATAGRAM_SIZE, PROTOCOL_VERSION, decode_packet, encode_packet, load_node_pb2

MAX_JOINTS = 8  # protocol/node-udp/node.options의 반복 필드 상한
REPORT_INTERVAL_S = 1.0
# 제어 서버 → 로봇 노드 방향의 메시지 (Envelope.body의 필드 이름)
INBOUND = ("move_to", "stream_setpoint", "heartbeat", "command", "estop")


def check_packet(pb, data: bytes, robot_id: int):
    """펌웨어의 수신 처리 순서대로 검사한다. (Envelope, "ok") 또는 (None, 버린 사유)"""
    envelope, reason = decode_packet(pb, data)
    if envelope is None:
        return None, reason
    if envelope.version != PROTOCOL_VERSION:
        return None, "bad_version"
    if envelope.robot_id != robot_id:
        return None, "wrong_robot"
    if envelope.WhichOneof("body") not in INBOUND:
        return None, "wrong_direction"
    return envelope, "ok"


def make_state(pb, joints: int):
    """움직이지 않는 로봇의 State. 배열의 자리를 구별할 수 있게 관절마다 위치를 다르게 둔다"""
    return pb.State(
        positions=[0.1 * (i + 1) for i in range(joints)],
        loads=[0.0] * joints,
        temps_c=[25] * joints,
        servo_errors=[0] * joints,
        safety_state=pb.SAFETY_STATE_IDLE,
    )


def apply_command(pb, state, kind: int):
    """Command를 적용한다. (AckResult, 한 일)"""
    if kind == pb.COMMAND_KIND_ESTOP_RELEASE:
        if state.safety_state != pb.SAFETY_STATE_ESTOP:
            return pb.ACK_RESULT_OK, "ESTOP이 아니어서 그대로다"
        state.safety_state = pb.SAFETY_STATE_IDLE
        return pb.ACK_RESULT_OK, "ESTOP을 풀었다"
    if kind in (pb.COMMAND_KIND_TORQUE_ON, pb.COMMAND_KIND_TORQUE_OFF):
        return pb.ACK_RESULT_OK, "토크는 흉내 내지 않는다"
    return pb.ACK_RESULT_INVALID, "모르는 kind다"


def enum_name(enum, value: int) -> str:
    """enum 값의 이름. 모르는 값이면 숫자 그대로"""
    try:
        return enum.Name(value)
    except ValueError:
        return str(value)


def format_counts(counts: Counter) -> str:
    return " ".join(f"{name}={count}" for name, count in counts.items()) or "-"


# ---------- 인자 ----------


def int_in_range(low: int, high: int):
    def parse(text: str) -> int:
        value = int(text)
        if not low <= value <= high:
            raise argparse.ArgumentTypeError(f"{low} ~ {high} 정수여야 한다")
        return value

    return parse


def positive_float(text: str) -> float:
    value = float(text)
    if not value > 0:  # NaN도 거른다
        raise argparse.ArgumentTypeError("0보다 커야 한다")
    return value


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="가상 로봇 노드: 노드 UDP 패킷을 받고 State를 보낸다.")
    parser.add_argument(
        "--port", type=int_in_range(1, 65535), default=DEFAULT_PORT, help=f"받을 UDP 포트 (기본 {DEFAULT_PORT})"
    )
    parser.add_argument(
        "--robot-id", type=int_in_range(1, 0xFFFFFFFF), default=1, help="이 노드의 robot_id. 다른 값은 버린다 (기본 1)"
    )
    parser.add_argument("--joints", type=int_in_range(1, MAX_JOINTS), default=6, help="관절 수 (기본 6)")
    parser.add_argument(
        "--state-hz", type=positive_float, default=50, help="State를 보내는 주기 [Hz] (기본 50, 임시값)"
    )
    return parser


# ---------- 실행 ----------


def main() -> int:
    args = build_parser().parse_args()
    pb = load_node_pb2()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("", args.port))
    except OSError as e:
        sys.exit(f"UDP {args.port}번 포트를 열지 못했다 ({e})")
    print(f"[virtual] robot_id={args.robot_id}, 관절 {args.joints}개, UDP {args.port}번 포트에서 수신")

    state = make_state(pb, args.joints)
    period_s = 1.0 / args.state_hz
    start = time.monotonic()
    peer = None  # State를 보낼 주소: 마지막으로 받은 유효한 패킷의 출발 주소
    last_command = None  # 마지막으로 적용한 Command의 (cmd_id, AckResult). 같은 cmd_id가 또 오면 재전송이다
    seq = 0
    received = Counter()  # 유효한 패킷, 메시지별
    dropped = Counter()  # 버린 데이터그램, 사유별
    sent = Counter()  # 보낸 패킷, 메시지별
    next_state = start
    next_report = start + REPORT_INTERVAL_S
    reported = ({}, {}, {})  # 마지막으로 출력한 누적 수

    def send(address, **body) -> None:
        nonlocal seq
        seq += 1
        envelope = pb.Envelope(
            version=PROTOCOL_VERSION,
            robot_id=args.robot_id,
            seq=seq,
            timestamp_us=int((time.monotonic() - start) * 1_000_000),  # 부팅 후 경과 시간
            **body,
        )
        sock.sendto(encode_packet(envelope), address)
        sent[envelope.WhichOneof("body")] += 1

    def summary() -> str:
        return f"받음 {format_counts(received)} | 버림 {format_counts(dropped)} | 보냄 {format_counts(sent)}"

    try:
        while True:
            now = time.monotonic()
            deadline = min(next_state, next_report) if peer else next_report
            readable, _, _ = select.select([sock], [], [], max(0.0, deadline - now))
            if readable:
                # +1: 최대 길이를 넘는 데이터그램을 알아보기 위함
                data, address = sock.recvfrom(MAX_DATAGRAM_SIZE + 1)
                envelope, result = check_packet(pb, data, args.robot_id)
                if envelope is None:
                    dropped[result] += 1
                else:
                    body = envelope.WhichOneof("body")
                    received[body] += 1
                    if address != peer:
                        print(f"[virtual] 제어 서버 {address[0]}:{address[1]} → State를 그리로 보낸다")
                        peer = address
                        next_state = time.monotonic()
                    if body == "estop" and state.safety_state != pb.SAFETY_STATE_ESTOP:
                        state.safety_state = pb.SAFETY_STATE_ESTOP
                        print("[virtual] EStop을 받았다 → ESTOP 고정")
                    elif body == "command":
                        command = envelope.command
                        if last_command is None or command.cmd_id != last_command[0]:
                            ack_result, note = apply_command(pb, state, command.kind)
                            last_command = (command.cmd_id, ack_result)
                            print(
                                f"[virtual] Command {enum_name(pb.CommandKind, command.kind)} (cmd_id={command.cmd_id})"
                                f" → {enum_name(pb.AckResult, ack_result)}: {note}"
                            )
                        # 재전송이면 다시 적용하지 않고 기억해 둔 결과만 다시 보낸다
                        send(address, ack=pb.Ack(cmd_id=command.cmd_id, result=last_command[1]))

            now = time.monotonic()
            if peer and now >= next_state:
                send(peer, state=state)
                next_state = max(next_state + period_s, now)  # 밀렸으면 몰아서 보내지 않는다

            if now >= next_report:
                next_report = now + REPORT_INTERVAL_S
                snapshot = (dict(received), dict(dropped), dict(sent))
                if snapshot != reported:  # 바뀌었을 때만 출력한다
                    reported = snapshot
                    print(f"[virtual] {summary()}")
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()

    print(f"[virtual] 끝: {summary()}")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:  # 루프 밖(시작 중)에서 Ctrl+C
        sys.exit(130)
