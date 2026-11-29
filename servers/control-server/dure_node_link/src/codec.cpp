#include "dure_node_link/codec.hpp"

#include <zlib.h>

namespace dure::node_link {

Delivery deliveryOf(pb::Envelope::BodyCase body) {
  switch (body) {
    case pb::Envelope::kStreamSetpoint:
    case pb::Envelope::kHeartbeat:
    case pb::Envelope::kState:
      return Delivery::kStream;
    case pb::Envelope::kMoveTo:
    case pb::Envelope::kCommand:
    case pb::Envelope::kAck:
      return Delivery::kReliable;
    case pb::Envelope::kEstop:
      return Delivery::kEStop;
    default:
      return Delivery::kUnknown;
  }
}

uint32_t crc32(const uint8_t* data, size_t len) {
  return static_cast<uint32_t>(::crc32(0L, data, static_cast<uInt>(len)));
}

std::string encode(const pb::Envelope& env) {
  std::string out = env.SerializeAsString();
  const uint32_t crc = crc32(reinterpret_cast<const uint8_t*>(out.data()), out.size());
  for (int i = 0; i < 4; ++i) out.push_back(static_cast<char>((crc >> (8 * i)) & 0xFF));
  if (out.size() > kMaxDatagramSize) return {};
  return out;
}

std::optional<pb::Envelope> decode(const uint8_t* data, size_t len) {
  if (len < kCrcSize || len > kMaxDatagramSize) return std::nullopt;
  const size_t n = len - kCrcSize;
  const uint32_t received = static_cast<uint32_t>(data[n]) | (static_cast<uint32_t>(data[n + 1]) << 8) |
                            (static_cast<uint32_t>(data[n + 2]) << 16) |
                            (static_cast<uint32_t>(data[n + 3]) << 24);
  if (received != crc32(data, n)) return std::nullopt;

  pb::Envelope env;
  if (!env.ParseFromArray(data, static_cast<int>(n))) return std::nullopt;
  if (env.body_case() == pb::Envelope::BODY_NOT_SET) return std::nullopt;
  return env;
}

}  // namespace dure::node_link
