import struct
import zlib

import pytest

from dure_tools.node_udp import codec, pb


def heartbeat(seq=1):
    return pb.Envelope(version=1, robot_id=1, seq=seq, heartbeat=pb.Heartbeat())


def test_roundtrip():
    env = pb.Envelope(
        version=1,
        robot_id=3,
        seq=42,
        timestamp_us=123456789,
        move_to=pb.MoveTo(cmd_id=7, targets=[0.1, -0.2, 0.3], duration_ms=1500),
    )
    assert codec.decode(codec.encode(env)) == env


def test_crc_is_zlib_crc32_little_endian():
    packet = codec.encode(heartbeat())
    payload, crc = packet[:-4], packet[-4:]
    assert crc == struct.pack("<I", zlib.crc32(payload))


def test_bad_crc_rejected_before_decoding():
    packet = bytearray(codec.encode(heartbeat()))
    packet[0] ^= 0xFF
    with pytest.raises(codec.CrcError):
        codec.decode(bytes(packet))


@pytest.mark.parametrize("packet", [b"", b"\x00\x01\x02"])
def test_short_packet_rejected(packet):
    with pytest.raises(codec.DecodeError):
        codec.decode(packet)


def test_empty_body_rejected():
    payload = pb.Envelope(version=1, robot_id=1).SerializeToString()
    with pytest.raises(codec.DecodeError):
        codec.decode(payload + struct.pack("<I", zlib.crc32(payload)))


def test_full_state_fits_max_datagram():
    env = pb.Envelope(
        version=1,
        robot_id=0xFFFFFFFF,
        seq=0xFFFFFFFF,
        timestamp_us=2**64 - 1,
        state=pb.State(
            positions=[-1.0e30] * 8,
            loads=[-1.0] * 8,
            temps_c=[2**32 - 1] * 8,
            servo_errors=[2**32 - 1] * 8,
            safety_state=pb.SAFETY_STATE_FAULT,
            cmd_id=2**32 - 1,
            cmd_status=pb.CMD_STATUS_PREEMPTED,
        ),
    )
    assert len(codec.encode(env)) <= codec.MAX_DATAGRAM_SIZE


def test_every_body_kind_has_delivery_class():
    kinds = {f.name for f in pb.Envelope.DESCRIPTOR.oneofs_by_name["body"].fields}
    assert kinds == set(codec.DELIVERY)


@pytest.mark.parametrize(
    "a,b,newer",
    [(2, 1, True), (1, 2, False), (1, 1, False), (0, 0xFFFFFFFF, True), (0xFFFFFFFF, 0, False)],
)
def test_seq_newer_wraps(a, b, newer):
    assert codec.seq_newer(a, b) is newer
