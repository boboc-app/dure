#include "driver/node_packet.h"

#include <pb_decode.h>

namespace {

// 표준 CRC-32 (Python zlib.crc32와 같음): 반사 다항식 0xEDB88320, 초기값·최종 XOR 0xFFFFFFFF
uint32_t crc32(const uint8_t* data, size_t len) {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
  }
  return ~crc;
}

uint32_t readLe32(const uint8_t* p) {
  return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

// 제어 서버 → 노드 방향의 메시지인가
bool isInbound(pb_size_t whichBody) {
  switch (whichBody) {
    case dure_node_v1_Envelope_move_to_tag:
    case dure_node_v1_Envelope_stream_setpoint_tag:
    case dure_node_v1_Envelope_heartbeat_tag:
    case dure_node_v1_Envelope_command_tag:
    case dure_node_v1_Envelope_estop_tag:
      return true;
    default:
      return false;
  }
}

}  // namespace

const char* decodeResultName(DecodeResult result) {
  switch (result) {
    case DecodeResult::kOk: return "ok";
    case DecodeResult::kTooShort: return "too_short";
    case DecodeResult::kTooLong: return "too_long";
    case DecodeResult::kBadCrc: return "bad_crc";
    case DecodeResult::kDecodeFailed: return "decode_failed";
    case DecodeResult::kBadVersion: return "bad_version";
    case DecodeResult::kWrongRobot: return "wrong_robot";
    case DecodeResult::kWrongDirection: return "wrong_direction";
    default: return "?";
  }
}

DecodeResult decodePacket(const uint8_t* data, size_t len, uint32_t robotId, Envelope& out) {
  if (len < kCrcSize) return DecodeResult::kTooShort;
  if (len > kMaxDatagramSize) return DecodeResult::kTooLong;

  // CRC를 먼저 확인한 뒤 디코딩한다
  const size_t bodyLen = len - kCrcSize;
  if (crc32(data, bodyLen) != readLe32(data + bodyLen)) return DecodeResult::kBadCrc;

  pb_istream_t stream = pb_istream_from_buffer(data, bodyLen);
  if (!pb_decode(&stream, dure_node_v1_Envelope_fields, &out)) return DecodeResult::kDecodeFailed;

  if (out.version != kProtocolVersion) return DecodeResult::kBadVersion;
  if (out.robot_id != robotId) return DecodeResult::kWrongRobot;
  if (!isInbound(out.which_body)) return DecodeResult::kWrongDirection;
  return DecodeResult::kOk;
}
