#include "driver/node_packet.h"

#include <zlib.h>

namespace {

// 표준 CRC-32 (Python zlib.crc32와 같음)
uint32_t crc32(const uint8_t* data, size_t len) {
  return uint32_t(::crc32(::crc32(0L, Z_NULL, 0), data, uInt(len)));
}

uint32_t readLe32(const uint8_t* p) {
  return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

// 로봇 노드 → 제어 서버 방향의 메시지인가
bool isInbound(Envelope::BodyCase body) { return body == Envelope::kState || body == Envelope::kAck; }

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

bool encodePacket(const Envelope& envelope, std::string& out) {
  if (!envelope.SerializeToString(&out)) return false;
  if (out.size() + kCrcSize > kMaxDatagramSize) return false;
  const uint32_t crc = crc32(reinterpret_cast<const uint8_t*>(out.data()), out.size());
  for (int shift = 0; shift < 32; shift += 8) out.push_back(char((crc >> shift) & 0xFF));
  return true;
}

DecodeResult decodePacket(const uint8_t* data, size_t len, uint32_t robotId, Envelope& out) {
  if (len < kCrcSize) return DecodeResult::kTooShort;
  if (len > kMaxDatagramSize) return DecodeResult::kTooLong;

  // CRC를 먼저 확인한 뒤 디코딩한다
  const size_t bodyLen = len - kCrcSize;
  if (crc32(data, bodyLen) != readLe32(data + bodyLen)) return DecodeResult::kBadCrc;

  if (!out.ParseFromArray(data, int(bodyLen))) return DecodeResult::kDecodeFailed;

  if (out.version() != kProtocolVersion) return DecodeResult::kBadVersion;
  if (out.robot_id() != robotId) return DecodeResult::kWrongRobot;
  if (!isInbound(out.body_case())) return DecodeResult::kWrongDirection;
  return DecodeResult::kOk;
}
