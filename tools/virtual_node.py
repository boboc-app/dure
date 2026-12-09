#!/usr/bin/env python3
"""가상 로봇 노드. 로봇 노드(펌웨어) 자리에서 노드 UDP 프로토콜로 제어 서버와 주고받는다.

지금은 제어 서버의 노드 링크를 확인하는 데 필요한 만큼만 한다.
- 받은 데이터그램을 펌웨어와 같은 순서로 검사하고 결과별로 센다
- 유효한 패킷을 받으면 그 출발 주소를 기억해, 그리로 State를 주기적으로 보낸다
- MoveTo와 StreamSetpoint를 받으면 지금 위치에서 목표까지 정해 준 시간에 걸쳐 곧게 움직인다 (IDLE이었으면 ACTIVE가
  된다). 새로 온 것이 진행 중이던 것을 대체한다
- MoveTo는 State의 cmd_id와 cmd_status로 진행을 알린다: RUNNING, 다 가면 DONE, 도중에 StreamSetpoint가 오면 PREEMPTED
- EStop을 받으면 그 자리에 멈추고 안전 상태를 ESTOP으로 고정한다. 진행 중이던 MoveTo는 FAILED가 된다.
  ESTOP 중에는 StreamSetpoint를 무시하고 MoveTo에는 REJECTED로 답한다
- MoveTo와 Command에는 Ack를 보낸다. 같은 cmd_id가 또 오면 재전송으로 보고, 다시 적용하지 않고 Ack만 다시 보낸다.
  ESTOP_RELEASE는 ESTOP을 풀어 IDLE로 돌린다. 토크는 흉내 내지 않는다 (TORQUE_ON·OFF는 OK만 답한다)
관절 한계, 속도 제한, 통신이 끊겼을 때의 TIMEOUT, FAULT는 흉내 내지 않는다.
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


class Robot:
    """움직이는 척하는 로봇: 안전 상태와 관절 위치를 갖고 명령을 적용한다. 시각은 부르는 쪽이 단조 시계로 준다"""

    def __init__(self, pb, joints: int):
        self.pb = pb
        self.safety_state = pb.SAFETY_STATE_IDLE
        # 배열의 자리를 구별할 수 있게 관절마다 시작 위치를 다르게 둔다
        self.positions = [0.1 * (i + 1) for i in range(joints)]
        self.motion = None  # 움직이는 중이면 (출발 위치, 목표 위치, 출발 시각, 걸리는 시간 [s])
        self.cmd_id = 0  # 추적 중인 MoveTo (0 = 없음)
        self.cmd_status = pb.CMD_STATUS_UNSPECIFIED

    def advance(self, now: float) -> None:
        """지금 시각의 위치로 옮긴다. 목표에 닿았으면 움직임을 끝낸다"""
        if self.motion is None:
            return
        start, targets, started, duration = self.motion
        ratio = 1.0 if duration <= 0 else min(1.0, (now - started) / duration)
        self.positions = [a + (b - a) * ratio for a, b in zip(start, targets)]
        if ratio >= 1.0:
            self.motion = None
            if self.cmd_status == self.pb.CMD_STATUS_RUNNING:
                self.cmd_status = self.pb.CMD_STATUS_DONE

    def state(self, now: float):
        self.advance(now)
        joints = len(self.positions)
        return self.pb.State(
            positions=self.positions,
            loads=[0.0] * joints,
            temps_c=[25] * joints,
            servo_errors=[0] * joints,
            safety_state=self.safety_state,
            cmd_id=self.cmd_id,
            cmd_status=self.cmd_status,
        )

    def estop(self, now: float) -> bool:
        """그 자리에 멈추고 ESTOP으로 고정한다. 새로 걸렸으면 True"""
        self.advance(now)
        self.motion = None
        if self.cmd_status == self.pb.CMD_STATUS_RUNNING:
            self.cmd_status = self.pb.CMD_STATUS_FAILED
        if self.safety_state == self.pb.SAFETY_STATE_ESTOP:
            return False
        self.safety_state = self.pb.SAFETY_STATE_ESTOP
        return True

    def stream_setpoint(self, setpoint, now: float):
        """연속 목표값을 적용한다. 적용하지 않았으면 그 사유"""
        if self.safety_state == self.pb.SAFETY_STATE_ESTOP:
            return "estop"
        if len(setpoint.targets) != len(self.positions):
            return "joint_count"
        self.advance(now)  # 진행 중이던 움직임은 지금 위치에서 새 목표로 바뀐다
        if self.cmd_status == self.pb.CMD_STATUS_RUNNING:
            self.cmd_status = self.pb.CMD_STATUS_PREEMPTED
        self.motion = (self.positions, list(setpoint.targets), now, setpoint.duration_ms / 1000)
        self.safety_state = self.pb.SAFETY_STATE_ACTIVE
        return None

    def move_to(self, move_to, now: float):
        """MoveTo를 적용한다. (AckResult, 한 일)"""
        pb = self.pb
        if self.safety_state == pb.SAFETY_STATE_ESTOP:
            return pb.ACK_RESULT_REJECTED, "ESTOP 중이다"
        if len(move_to.targets) != len(self.positions):
            return pb.ACK_RESULT_INVALID, f"관절이 {len(move_to.targets)}개다"
        self.advance(now)  # 진행 중이던 움직임은 지금 위치에서 새 목표로 바뀐다
        self.motion = (self.positions, list(move_to.targets), now, move_to.duration_ms / 1000)
        self.cmd_id = move_to.cmd_id
        self.cmd_status = pb.CMD_STATUS_RUNNING
        self.safety_state = pb.SAFETY_STATE_ACTIVE
        return pb.ACK_RESULT_OK, f"{move_to.duration_ms} ms에 걸쳐 움직인다"

    def command(self, kind: int):
        """Command를 적용한다. (AckResult, 한 일)"""
        pb = self.pb
        if kind == pb.COMMAND_KIND_ESTOP_RELEASE:
            if self.safety_state != pb.SAFETY_STATE_ESTOP:
                return pb.ACK_RESULT_OK, "ESTOP이 아니어서 그대로다"
            self.safety_state = pb.SAFETY_STATE_IDLE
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

    robot = Robot(pb, args.joints)
    period_s = 1.0 / args.state_hz
    start = time.monotonic()
    peer = None  # State를 보낼 주소: 마지막으로 받은 유효한 패킷의 출발 주소
    # 마지막으로 적용한 Reliable 명령(MoveTo, Command)의 (cmd_id, AckResult). 같은 cmd_id가 또 오면 재전송이다
    last_reliable = None
    seq = 0
    received = Counter()  # 유효한 패킷, 메시지별
    dropped = Counter()  # 버린 데이터그램, 사유별
    ignored = Counter()  # 유효하지만 적용하지 않은 목표값, 사유별
    sent = Counter()  # 보낸 패킷, 메시지별
    next_state = start
    next_report = start + REPORT_INTERVAL_S
    reported = ({}, {}, {}, {})  # 마지막으로 출력한 누적 수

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
        skipped = f" | 무시 {format_counts(ignored)}" if ignored else ""
        return f"받음 {format_counts(received)} | 버림 {format_counts(dropped)}{skipped} | 보냄 {format_counts(sent)}"

    try:
        while True:
            now = time.monotonic()
            deadline = min(next_state, next_report) if peer else next_report
            readable, _, _ = select.select([sock], [], [], max(0.0, deadline - now))
            if readable:
                # +1: 최대 길이를 넘는 데이터그램을 알아보기 위함
                data, address = sock.recvfrom(MAX_DATAGRAM_SIZE + 1)
                envelope, result = check_packet(pb, data, args.robot_id)
                now = time.monotonic()
                if envelope is None:
                    dropped[result] += 1
                else:
                    body = envelope.WhichOneof("body")
                    received[body] += 1
                    if address != peer:
                        print(f"[virtual] 제어 서버 {address[0]}:{address[1]} → State를 그리로 보낸다")
                        peer = address
                        next_state = now
                    if body == "estop":
                        if robot.estop(now):
                            print("[virtual] EStop을 받았다 → ESTOP 고정")
                    elif body == "stream_setpoint":
                        reason = robot.stream_setpoint(envelope.stream_setpoint, now)
                        if reason:
                            ignored[reason] += 1
                    elif body in ("command", "move_to"):
                        cmd_id = getattr(envelope, body).cmd_id
                        if last_reliable is None or cmd_id != last_reliable[0]:
                            if body == "command":
                                name = f"Command {enum_name(pb.CommandKind, envelope.command.kind)}"
                                ack_result, note = robot.command(envelope.command.kind)
                            else:
                                name = "MoveTo"
                                ack_result, note = robot.move_to(envelope.move_to, now)
                            last_reliable = (cmd_id, ack_result)
                            print(f"[virtual] {name} (cmd_id={cmd_id}) → {enum_name(pb.AckResult, ack_result)}: {note}")
                        # 재전송이면 다시 적용하지 않고 기억해 둔 결과만 다시 보낸다
                        send(address, ack=pb.Ack(cmd_id=cmd_id, result=last_reliable[1]))

            now = time.monotonic()
            if peer and now >= next_state:
                send(peer, state=robot.state(now))
                next_state = max(next_state + period_s, now)  # 밀렸으면 몰아서 보내지 않는다

            if now >= next_report:
                next_report = now + REPORT_INTERVAL_S
                snapshot = (dict(received), dict(dropped), dict(ignored), dict(sent))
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
