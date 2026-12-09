"""노드 UDP 패킷을 만들고 푸는 코드. tools/의 스크립트들이 같이 쓴다.

형식의 단일 출처는 protocol/node-udp다.
    데이터그램 1개 = [Envelope 인코딩 바이트][CRC-32, 4바이트 little-endian]
.proto는 실행할 때마다 임시 폴더에 컴파일한다 (생성 코드는 저장소에 두지 않는다).
"""

from __future__ import annotations

import importlib.util
import struct
import sys
import tempfile
import zlib
from pathlib import Path
from types import ModuleType

try:
    from google.protobuf.message import DecodeError
    from grpc_tools import protoc
except ImportError:
    sys.exit("protobuf·grpcio-tools가 필요하다: pip install -r tools/requirements.txt")

PROTO_PATH = Path(__file__).resolve().parent.parent / "protocol" / "node-udp" / "node.proto"
PROTOCOL_VERSION = 1
DEFAULT_PORT = 47000  # 임시값. 로봇 노드 설정의 control.port와 같게 둔다
CRC_SIZE = 4
MAX_DATAGRAM_SIZE = 223  # nanopb 기준 Envelope 최대 219바이트 + CRC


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


def decode_packet(pb: ModuleType, data: bytes):
    """데이터그램을 Envelope로 푼다. (Envelope, None) 또는 (None, 버린 사유)를 돌려준다.

    길이 → CRC → 디코딩 순서로 보고, 사유 이름은 펌웨어의 DecodeResult와 같다.
    version·robot_id·방향은 받는 쪽이 본다.
    """
    if len(data) < CRC_SIZE:
        return None, "too_short"
    if len(data) > MAX_DATAGRAM_SIZE:
        return None, "too_long"
    body = data[:-CRC_SIZE]
    if zlib.crc32(body) != struct.unpack("<I", data[-CRC_SIZE:])[0]:
        return None, "bad_crc"
    envelope = pb.Envelope()
    try:
        envelope.ParseFromString(body)
    except DecodeError:
        return None, "decode_failed"
    return envelope, None
