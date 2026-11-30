#!/usr/bin/env python3
"""노드 UDP 프로토콜 테스트 패킷 송신기.

protocol/node-udp/node.proto로 Envelope를 만들고 CRC-32를 붙여 로봇 노드로 보낸다.
.proto는 실행할 때마다 임시 폴더에 컴파일한다 (생성 코드는 저장소에 두지 않는다).
"""

from __future__ import annotations

import argparse
import importlib.util
import socket
import struct
import sys
import tempfile
import time
import zlib
from pathlib import Path
from types import ModuleType

try:
    from google.protobuf import text_format
    from grpc_tools import protoc
except ImportError:
    sys.exit("protobuf·grpcio-tools가 필요하다: pip install -r tools/requirements.txt")

PROTO_PATH = Path(__file__).resolve().parent.parent / "protocol" / "node-udp" / "node.proto"
PROTOCOL_VERSION = 1
DEFAULT_PORT = 47000  # 임시값. 펌웨어 config.example.ini의 control.port와 같게 둔다
UINT32_MAX = 0xFFFFFFFF

COMMAND_KINDS = {
    "torque-on": "COMMAND_KIND_TORQUE_ON",
    "torque-off": "COMMAND_KIND_TORQUE_OFF",
    "estop-release": "COMMAND_KIND_ESTOP_RELEASE",
}
CMD_ID_HELP = "기본: 실행할 때마다 다른 값. --count로 반복하면 같은 값(재전송)"

EXAMPLES = """\
예:
  %(prog)s 192.168.0.42 heartbeat
  %(prog)s 192.168.0.42 move-to 0 -0.5 0 0 0 0 --duration-ms 1500
  %(prog)s 192.168.0.42 stream 0 0.1 0 0 0 0 --count 0 --interval-ms 33
  %(prog)s 192.168.0.42 command torque-on
  %(prog)s 192.168.0.42 estop --count 5 --interval-ms 10
  %(prog)s 192.168.0.42 heartbeat --bad-crc        (노드에서 bad_crc로 버려지는지 확인)
"""


def load_node_pb2() -> ModuleType:
    """node.proto를 임시 폴더에 컴파일해 node_pb2 모듈로 불러온다."""
    with tempfile.TemporaryDirectory() as out_dir:
        args = ["protoc", f"--proto_path={PROTO_PATH.parent}", f"--python_out={out_dir}", str(PROTO_PATH)]
        if protoc.main(args) != 0:
            sys.exit(f"{PROTO_PATH} 컴파일 실패")
        spec = importlib.util.spec_from_file_location("node_pb2", Path(out_dir) / "node_pb2.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    return module


def encode_packet(envelope) -> bytes:
    """데이터그램 = [Envelope 인코딩 바이트][CRC-32, 4바이트 little-endian]"""
    body = envelope.SerializeToString()
    return body + struct.pack("<I", zlib.crc32(body))


def fill_body(pb: ModuleType, envelope, args: argparse.Namespace) -> None:
    if args.message == "heartbeat":
        envelope.heartbeat.SetInParent()
    elif args.message == "estop":
        envelope.estop.SetInParent()
    elif args.message == "move-to":
        envelope.move_to.cmd_id = args.cmd_id
        envelope.move_to.targets.extend(args.targets)
        envelope.move_to.duration_ms = args.duration_ms
    elif args.message == "stream":
        envelope.stream_setpoint.targets.extend(args.targets)
        envelope.stream_setpoint.duration_ms = args.duration_ms
    elif args.message == "command":
        envelope.command.cmd_id = args.cmd_id
        envelope.command.kind = pb.CommandKind.Value(COMMAND_KINDS[args.kind])


def default_cmd_id() -> int:
    # 실행할 때마다 달라지게 한다. 프로토콜상 노드는 같은 cmd_id를 재전송으로 보고 다시 적용하지 않는다
    return time.time_ns() // 1_000_000 % UINT32_MAX + 1


# ---------- 인자 ----------


def uint32(text: str) -> int:
    value = int(text)
    if not 0 <= value <= UINT32_MAX:
        raise argparse.ArgumentTypeError(f"0 ~ {UINT32_MAX} 정수여야 한다")
    return value


def cmd_id(text: str) -> int:
    value = uint32(text)
    if value == 0:
        raise argparse.ArgumentTypeError("1 이상이어야 한다 (0 = 없음)")
    return value


def port_number(text: str) -> int:
    value = int(text)
    if not 1 <= value <= 65535:
        raise argparse.ArgumentTypeError("1 ~ 65535 정수여야 한다")
    return value


def non_negative_int(text: str) -> int:
    value = int(text)
    if value < 0:
        raise argparse.ArgumentTypeError("0 이상이어야 한다")
    return value


def non_negative_float(text: str) -> float:
    value = float(text)
    if not value >= 0:  # NaN도 거른다
        raise argparse.ArgumentTypeError("0 이상이어야 한다")
    return value


def build_parser() -> argparse.ArgumentParser:
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--port", type=port_number, default=DEFAULT_PORT, help=f"노드 UDP 포트 (기본 {DEFAULT_PORT})")
    common.add_argument("--robot-id", type=uint32, default=1, help="Envelope.robot_id (기본 1)")
    common.add_argument(
        "--protocol-version", type=uint32, default=PROTOCOL_VERSION, help=f"Envelope.version (기본 {PROTOCOL_VERSION})"
    )
    common.add_argument("--seq", type=uint32, default=1, help="첫 패킷의 seq. 이후 1씩 증가 (기본 1)")
    common.add_argument("--count", type=non_negative_int, default=1, help="보낼 횟수. 0이면 Ctrl+C까지 (기본 1)")
    common.add_argument("--interval-ms", type=non_negative_float, default=100, help="반복 간격 (기본 100)")
    common.add_argument("--bad-crc", action="store_true", help="CRC를 일부러 틀리게 보낸다")

    parser = argparse.ArgumentParser(
        description="노드 UDP 프로토콜 테스트 패킷을 로봇 노드로 보낸다.",
        epilog=EXAMPLES,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("host", help="노드 IP (시리얼의 '[wifi] 연결됨 IP=...'). 브로드캐스트 주소도 된다")
    messages = parser.add_subparsers(dest="message", required=True, metavar="MESSAGE")

    messages.add_parser("heartbeat", parents=[common], help="Heartbeat")
    messages.add_parser("estop", parents=[common], help="EStop (프로토콜상 여러 번 연달아 보낸다)")

    move_to = messages.add_parser("move-to", parents=[common], help="MoveTo: 지점 간 이동 (Reliable)")
    move_to.add_argument("targets", type=float, nargs="+", metavar="RAD", help="관절별 절대 목표 위치 [rad]")
    move_to.add_argument("--duration-ms", type=uint32, default=2000, help="도착까지 걸릴 시간 (기본 2000)")
    move_to.add_argument("--cmd-id", type=cmd_id, help=CMD_ID_HELP)

    stream = messages.add_parser("stream", parents=[common], help="StreamSetpoint: 연속 목표값 (Stream)")
    stream.add_argument("targets", type=float, nargs="+", metavar="RAD", help="관절별 절대 목표 위치 [rad]")
    stream.add_argument("--duration-ms", type=uint32, help="보간 시간 (기본: --interval-ms의 1.5배)")

    command = messages.add_parser("command", parents=[common], help="Command: 상태 변경 (Reliable)")
    command.add_argument("kind", choices=COMMAND_KINDS)
    command.add_argument("--cmd-id", type=cmd_id, help=CMD_ID_HELP)

    return parser


# ---------- 송신 ----------


def main() -> int:
    args = build_parser().parse_args()
    if args.message in ("move-to", "command") and args.cmd_id is None:
        args.cmd_id = default_cmd_id()
    if args.message == "stream" and args.duration_ms is None:
        args.duration_ms = round(args.interval_ms * 1.5)

    try:
        address = (socket.gethostbyname(args.host), args.port)
    except OSError as e:
        sys.exit(f"{args.host}: 주소를 찾지 못했다 ({e})")

    pb = load_node_pb2()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)  # 브로드캐스트 주소로도 보낼 수 있게

    interval_s = args.interval_ms / 1000
    start = time.monotonic()
    sent = 0
    try:
        while args.count == 0 or sent < args.count:
            if sent > 0:  # 누적 오차가 없도록 시작 시각 기준으로 맞춘다
                time.sleep(max(0.0, start + sent * interval_s - time.monotonic()))

            envelope = pb.Envelope(
                version=args.protocol_version,
                robot_id=args.robot_id,
                seq=(args.seq + sent) & UINT32_MAX,
                timestamp_us=time.monotonic_ns() // 1000,  # 이 도구의 단조 시계 기준
            )
            fill_body(pb, envelope, args)
            packet = encode_packet(envelope)
            if args.bad_crc:
                packet = packet[:-4] + bytes(b ^ 0xFF for b in packet[-4:])

            try:
                sock.sendto(packet, address)
            except OSError as e:
                sys.exit(f"{address[0]}:{address[1]}로 보내지 못했다 ({e})")
            sent += 1

            summary = text_format.MessageToString(envelope, as_one_line=True)
            crc_note = " (CRC 틀림)" if args.bad_crc else ""
            print(f"-> {address[0]}:{address[1]} {len(packet)}바이트{crc_note} | {summary}")
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()

    print(f"{sent}개 보냄")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:  # 송신 루프 밖(시작 중)에서 Ctrl+C
        sys.exit(130)
