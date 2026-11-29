#include "dure/node_protocol.h"

#include <pb_decode.h>
#include <pb_encode.h>

#include "dure/crc32.h"

namespace dure {

Delivery deliveryOf(pb_size_t which_body) {
  switch (which_body) {
    case dure_node_v1_Envelope_stream_setpoint_tag:
    case dure_node_v1_Envelope_heartbeat_tag:
    case dure_node_v1_Envelope_state_tag:
      return Delivery::kStream;
    case dure_node_v1_Envelope_move_to_tag:
    case dure_node_v1_Envelope_command_tag:
    case dure_node_v1_Envelope_ack_tag:
      return Delivery::kReliable;
    case dure_node_v1_Envelope_estop_tag:
      return Delivery::kEStop;
    default:
      return Delivery::kUnknown;
  }
}

DecodeResult decodePacket(const uint8_t* packet, size_t len, dure_node_v1_Envelope* out) {
  if (len < kCrcSize) return DecodeResult::kTooShort;
  if (len > kMaxDatagramSize) return DecodeResult::kTooLarge;

  const size_t payload_len = len - kCrcSize;
  const uint8_t* c = packet + payload_len;
  const uint32_t received = static_cast<uint32_t>(c[0]) | (static_cast<uint32_t>(c[1]) << 8) |
                            (static_cast<uint32_t>(c[2]) << 16) | (static_cast<uint32_t>(c[3]) << 24);
  if (received != crc32(packet, payload_len)) return DecodeResult::kBadCrc;

  *out = dure_node_v1_Envelope_init_zero;
  pb_istream_t stream = pb_istream_from_buffer(packet, payload_len);
  if (!pb_decode(&stream, dure_node_v1_Envelope_fields, out)) return DecodeResult::kBadProtobuf;
  if (out->which_body == 0) return DecodeResult::kEmptyBody;
  return DecodeResult::kOk;
}

size_t encodePacket(const dure_node_v1_Envelope& env, uint8_t* buf, size_t buf_size) {
  if (buf_size < kMaxDatagramSize) return 0;
  pb_ostream_t stream = pb_ostream_from_buffer(buf, buf_size - kCrcSize);
  if (!pb_encode(&stream, dure_node_v1_Envelope_fields, &env)) return 0;

  const size_t n = stream.bytes_written;
  const uint32_t crc = crc32(buf, n);
  buf[n + 0] = static_cast<uint8_t>(crc);
  buf[n + 1] = static_cast<uint8_t>(crc >> 8);
  buf[n + 2] = static_cast<uint8_t>(crc >> 16);
  buf[n + 3] = static_cast<uint8_t>(crc >> 24);
  return n + kCrcSize;
}

}  // namespace dure
