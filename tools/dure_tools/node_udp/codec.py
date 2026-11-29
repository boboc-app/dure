"""노드 UDP 패킷 코덱.

UDP 데이터그램 1개 = [Envelope 인코딩 바이트][CRC-32, 4바이트 little-endian]
규칙의 출처: protocol/node-udp/README.md
"""

from __future__ import annotations

import enum
import struct
import zlib

from . import pb

PROTOCOL_VERSION = 1
CRC_SIZE = 4
# nanopb 기준 Envelope 최대 219바이트 + CRC 4바이트
MAX_DATAGRAM_SIZE = 223


class Delivery(enum.Enum):
    """메시지 부류. 전송·수신 처리 방식을 정한다."""

    STREAM = "stream"  # Ack 없음, 오래된 seq는 버림
    RELIABLE = "reliable"  # Ack가 올 때까지 재전송, cmd_id로 중복 제거
    ESTOP = "estop"  # 여러 번 연달아 전송, 한 번만 받아도 정지 고정


# 메시지 타입(oneof 필드 이름) → 부류. 펌웨어의 deliveryOf()와 같은 표를 유지한다.
DELIVERY: dict[str, Delivery] = {
    "move_to": Delivery.RELIABLE,
    "stream_setpoint": Delivery.STREAM,
    "heartbeat": Delivery.STREAM,
    "command": Delivery.RELIABLE,
    "estop": Delivery.ESTOP,
    "state": Delivery.STREAM,
    "ack": Delivery.RELIABLE,  # Reliable 명령의 응답. 응답 자체는 재전송하지 않는다
}


class DecodeError(ValueError):
    """패킷을 버려야 하는 경우."""


class CrcError(DecodeError):
    pass


def crc32(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


def encode(envelope: pb.Envelope) -> bytes:
    payload = envelope.SerializeToString()
    packet = payload + struct.pack("<I", crc32(payload))
    if len(packet) > MAX_DATAGRAM_SIZE:
        raise ValueError(f"packet too large: {len(packet)} > {MAX_DATAGRAM_SIZE}")
    return packet


def decode(packet: bytes) -> pb.Envelope:
    """CRC를 먼저 확인한 뒤 디코딩한다. 버전·robot_id 검사는 호출 측 몫이다."""
    if len(packet) < CRC_SIZE:
        raise DecodeError(f"packet too short: {len(packet)}")
    if len(packet) > MAX_DATAGRAM_SIZE:
        raise DecodeError(f"packet too large: {len(packet)}")
    payload, (received,) = packet[:-CRC_SIZE], struct.unpack("<I", packet[-CRC_SIZE:])
    expected = crc32(payload)
    if received != expected:
        raise CrcError(f"crc mismatch: got {received:#010x}, expected {expected:#010x}")
    envelope = pb.Envelope()
    try:
        envelope.ParseFromString(payload)
    except Exception as e:  # protobuf DecodeError
        raise DecodeError(f"protobuf decode failed: {e}") from e
    if envelope.WhichOneof("body") is None:
        raise DecodeError("empty body")
    return envelope


def body_kind(envelope: pb.Envelope) -> str:
    kind = envelope.WhichOneof("body")
    if kind is None:
        raise DecodeError("empty body")
    return kind


def delivery_of(envelope: pb.Envelope) -> Delivery:
    return DELIVERY[body_kind(envelope)]


def seq_newer(a: int, b: int) -> bool:
    """32비트 랩어라운드를 고려해 a가 b보다 나중이면 True."""
    diff = (a - b) & 0xFFFFFFFF
    return diff != 0 and diff < 0x80000000
