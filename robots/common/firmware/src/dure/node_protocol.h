#pragma once
// 노드 UDP 패킷 코덱 (protocol/node-udp/README.md)
//   UDP 데이터그램 1개 = [Envelope 인코딩 바이트][CRC-32, 4바이트 little-endian]

#include <cstddef>
#include <cstdint>

#include "node.pb.h"  // nanopb가 protocol/node-udp/node.proto에서 생성

namespace dure {

constexpr uint32_t kProtocolVersion = 1;
constexpr size_t kCrcSize = 4;
constexpr size_t kMaxDatagramSize = dure_node_v1_Envelope_size + kCrcSize;  // 223

// 메시지 부류. tools/dure_tools/node_udp/codec.py의 DELIVERY와 같은 표를 유지한다.
enum class Delivery : uint8_t {
  kStream,    // Ack 없음, 오래된 seq는 버림
  kReliable,  // Ack가 올 때까지 재전송, cmd_id로 중복 제거
  kEStop,     // 여러 번 연달아 전송, 한 번만 받아도 정지 고정
  kUnknown,
};

Delivery deliveryOf(pb_size_t which_body);

enum class DecodeResult : uint8_t { kOk, kTooShort, kTooLarge, kBadCrc, kBadProtobuf, kEmptyBody };

// CRC를 먼저 확인한 뒤 디코딩한다. 버전·robot_id 검사는 호출 측 몫이다.
DecodeResult decodePacket(const uint8_t* packet, size_t len, dure_node_v1_Envelope* out);

// 성공 시 패킷 길이, 실패 시 0. buf는 kMaxDatagramSize 이상이어야 한다.
size_t encodePacket(const dure_node_v1_Envelope& env, uint8_t* buf, size_t buf_size);

// 32비트 랩어라운드를 고려해 a가 b보다 나중이면 true
inline bool seqNewer(uint32_t a, uint32_t b) {
  const uint32_t diff = a - b;
  return diff != 0 && diff < 0x80000000u;
}

}  // namespace dure
