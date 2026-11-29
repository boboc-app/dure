// 패킷 코덱·CRC·STS 체크섬 단위 테스트 (pio test -e native)

#include <unity.h>

#include <cstring>

#include "dure/crc32.h"
#include "dure/node_protocol.h"
#include "dure/sts_bus.h"

void setUp() {}
void tearDown() {}

void test_crc32_matches_zlib() {
  // zlib.crc32(b"123456789") == 0xCBF43926 (CRC-32 표준 검사값)
  const char* s = "123456789";
  TEST_ASSERT_EQUAL_HEX32(0xCBF43926u, dure::crc32(reinterpret_cast<const uint8_t*>(s), 9));
}

void test_heartbeat_bytes_match_python() {
  // tools: codec.encode(Envelope(version=1, robot_id=1, seq=1, heartbeat=Heartbeat())).hex()
  //        == "080110011801620021f8a2ed"
  dure_node_v1_Envelope env = dure_node_v1_Envelope_init_zero;
  env.version = 1;
  env.robot_id = 1;
  env.seq = 1;
  env.which_body = dure_node_v1_Envelope_heartbeat_tag;
  uint8_t buf[dure::kMaxDatagramSize];
  const size_t n = dure::encodePacket(env, buf, sizeof(buf));
  const uint8_t expected[] = {0x08, 0x01, 0x10, 0x01, 0x18, 0x01, 0x62, 0x00, 0x21, 0xf8, 0xa2, 0xed};
  TEST_ASSERT_EQUAL_size_t(sizeof(expected), n);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, buf, n);
}

void test_roundtrip_move_to() {
  dure_node_v1_Envelope env = dure_node_v1_Envelope_init_zero;
  env.version = 1;
  env.robot_id = 3;
  env.seq = 42;
  env.timestamp_us = 123456789ull;
  env.which_body = dure_node_v1_Envelope_move_to_tag;
  env.body.move_to.cmd_id = 7;
  env.body.move_to.targets_count = 3;
  env.body.move_to.targets[0] = 0.1f;
  env.body.move_to.targets[1] = -0.2f;
  env.body.move_to.targets[2] = 0.3f;
  env.body.move_to.duration_ms = 1500;

  uint8_t buf[dure::kMaxDatagramSize];
  const size_t n = dure::encodePacket(env, buf, sizeof(buf));
  TEST_ASSERT_GREATER_THAN(0, n);

  dure_node_v1_Envelope out;
  TEST_ASSERT_EQUAL(static_cast<int>(dure::DecodeResult::kOk), static_cast<int>(dure::decodePacket(buf, n, &out)));
  TEST_ASSERT_EQUAL(dure_node_v1_Envelope_move_to_tag, out.which_body);
  TEST_ASSERT_EQUAL_UINT32(7, out.body.move_to.cmd_id);
  TEST_ASSERT_EQUAL(3, out.body.move_to.targets_count);
  TEST_ASSERT_EQUAL_FLOAT(-0.2f, out.body.move_to.targets[1]);
  TEST_ASSERT_EQUAL_UINT64(123456789ull, out.timestamp_us);
}

void test_bad_crc_rejected() {
  dure_node_v1_Envelope env = dure_node_v1_Envelope_init_zero;
  env.version = 1;
  env.which_body = dure_node_v1_Envelope_estop_tag;
  uint8_t buf[dure::kMaxDatagramSize];
  const size_t n = dure::encodePacket(env, buf, sizeof(buf));
  buf[0] ^= 0xFF;
  dure_node_v1_Envelope out;
  TEST_ASSERT_EQUAL(static_cast<int>(dure::DecodeResult::kBadCrc), static_cast<int>(dure::decodePacket(buf, n, &out)));
}

void test_short_packet_rejected() {
  const uint8_t buf[3] = {0, 1, 2};
  dure_node_v1_Envelope out;
  TEST_ASSERT_EQUAL(static_cast<int>(dure::DecodeResult::kTooShort), static_cast<int>(dure::decodePacket(buf, 3, &out)));
}

void test_delivery_table() {
  TEST_ASSERT_EQUAL(static_cast<int>(dure::Delivery::kReliable), static_cast<int>(dure::deliveryOf(dure_node_v1_Envelope_move_to_tag)));
  TEST_ASSERT_EQUAL(static_cast<int>(dure::Delivery::kStream), static_cast<int>(dure::deliveryOf(dure_node_v1_Envelope_stream_setpoint_tag)));
  TEST_ASSERT_EQUAL(static_cast<int>(dure::Delivery::kStream), static_cast<int>(dure::deliveryOf(dure_node_v1_Envelope_heartbeat_tag)));
  TEST_ASSERT_EQUAL(static_cast<int>(dure::Delivery::kReliable), static_cast<int>(dure::deliveryOf(dure_node_v1_Envelope_command_tag)));
  TEST_ASSERT_EQUAL(static_cast<int>(dure::Delivery::kEStop), static_cast<int>(dure::deliveryOf(dure_node_v1_Envelope_estop_tag)));
  TEST_ASSERT_EQUAL(static_cast<int>(dure::Delivery::kStream), static_cast<int>(dure::deliveryOf(dure_node_v1_Envelope_state_tag)));
  TEST_ASSERT_EQUAL(static_cast<int>(dure::Delivery::kReliable), static_cast<int>(dure::deliveryOf(dure_node_v1_Envelope_ack_tag)));
}

void test_seq_newer_wraps() {
  TEST_ASSERT_TRUE(dure::seqNewer(2, 1));
  TEST_ASSERT_FALSE(dure::seqNewer(1, 2));
  TEST_ASSERT_FALSE(dure::seqNewer(1, 1));
  TEST_ASSERT_TRUE(dure::seqNewer(0, 0xFFFFFFFFu));
}

void test_sts_checksum_and_sign() {
  // PING id=1: FF FF 01 02 01 FB
  TEST_ASSERT_EQUAL_HEX8(0xFB, dure::sts::checksum(1, 2, dure::sts::kInstPing, nullptr, 0));
  TEST_ASSERT_EQUAL_INT16(-500, dure::sts::decodeSignMagnitude(0x0400 | 500, 10));
  TEST_ASSERT_EQUAL_INT16(500, dure::sts::decodeSignMagnitude(500, 10));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_crc32_matches_zlib);
  RUN_TEST(test_heartbeat_bytes_match_python);
  RUN_TEST(test_roundtrip_move_to);
  RUN_TEST(test_bad_crc_rejected);
  RUN_TEST(test_short_packet_rejected);
  RUN_TEST(test_delivery_table);
  RUN_TEST(test_seq_newer_wraps);
  RUN_TEST(test_sts_checksum_and_sign);
  return UNITY_END();
}
