#include <gtest/gtest.h>

#include <cstring>
#include <string>

#include "dure_node_link/codec.hpp"

using namespace dure::node_link;

TEST(Codec, Crc32MatchesZlibCheckValue) {
  const char* s = "123456789";
  EXPECT_EQ(crc32(reinterpret_cast<const uint8_t*>(s), 9), 0xCBF43926u);
}

TEST(Codec, HeartbeatBytesMatchPythonAndFirmware) {
  // tools: codec.encode(Envelope(version=1, robot_id=1, seq=1, heartbeat=Heartbeat())).hex()
  pb::Envelope env;
  env.set_version(1);
  env.set_robot_id(1);
  env.set_seq(1);
  env.mutable_heartbeat();
  const std::string packet = encode(env);
  const std::string expected("\x08\x01\x10\x01\x18\x01\x62\x00\x21\xf8\xa2\xed", 12);
  EXPECT_EQ(packet, expected);
}

TEST(Codec, Roundtrip) {
  pb::Envelope env;
  env.set_version(1);
  env.set_robot_id(2);
  env.set_seq(10);
  auto* m = env.mutable_move_to();
  m->set_cmd_id(3);
  m->add_targets(0.5f);
  m->add_targets(-0.25f);
  m->set_duration_ms(800);
  const std::string packet = encode(env);
  const auto out = decode(reinterpret_cast<const uint8_t*>(packet.data()), packet.size());
  ASSERT_TRUE(out.has_value());
  EXPECT_EQ(out->move_to().cmd_id(), 3u);
  EXPECT_FLOAT_EQ(out->move_to().targets(1), -0.25f);
  EXPECT_EQ(deliveryOf(out->body_case()), Delivery::kReliable);
}

TEST(Codec, BadCrcRejected) {
  pb::Envelope env;
  env.set_version(1);
  env.mutable_estop();
  std::string packet = encode(env);
  packet[0] = static_cast<char>(packet[0] ^ 0xFF);
  EXPECT_FALSE(decode(reinterpret_cast<const uint8_t*>(packet.data()), packet.size()).has_value());
}

TEST(Codec, SeqNewerWraps) {
  EXPECT_TRUE(seqNewer(2, 1));
  EXPECT_FALSE(seqNewer(1, 1));
  EXPECT_TRUE(seqNewer(0, 0xFFFFFFFFu));
}
