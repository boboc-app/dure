#pragma once
// 노드 UDP 패킷 코덱 (protocol/node-udp/README.md)
//   UDP 데이터그램 1개 = [Envelope 인코딩 바이트][CRC-32, 4바이트 little-endian]

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

#include "node.pb.h"

namespace dure::node_link {

namespace pb = ::dure::node::v1;

constexpr uint32_t kProtocolVersion = 1;
constexpr size_t kCrcSize = 4;
constexpr size_t kMaxDatagramSize = 223;  // nanopb 기준 Envelope 최대 219 + CRC 4

// 메시지 부류. tools의 DELIVERY, 펌웨어의 deliveryOf()와 같은 표를 유지한다.
enum class Delivery { kStream, kReliable, kEStop, kUnknown };

Delivery deliveryOf(pb::Envelope::BodyCase body);

uint32_t crc32(const uint8_t* data, size_t len);

// payload + CRC. 최대 길이를 넘으면 빈 문자열
std::string encode(const pb::Envelope& env);

// CRC를 먼저 확인한 뒤 디코딩한다. 실패하면 nullopt. 버전·robot_id 검사는 호출 측 몫이다.
std::optional<pb::Envelope> decode(const uint8_t* data, size_t len);

// 32비트 랩어라운드를 고려해 a가 b보다 나중이면 true
inline bool seqNewer(uint32_t a, uint32_t b) {
  const uint32_t diff = a - b;
  return diff != 0 && diff < 0x80000000u;
}

}  // namespace dure::node_link
