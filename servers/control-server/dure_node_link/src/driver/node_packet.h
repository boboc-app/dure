#pragma once

// 노드 UDP 데이터그램을 만들고 푼다. 형식의 단일 출처는 protocol/node-udp.
//   데이터그램 1개 = [Envelope 인코딩 바이트][CRC-32, 4바이트 little-endian]
// 펌웨어의 driver/node_packet과 짝이다. 방향만 반대다 (제어 서버가 보내고, 로봇 노드가 보낸 것을 받는다).

#include <cstddef>
#include <cstdint>
#include <string>

#include "node.pb.h"

using Envelope = dure::node::v1::Envelope;

constexpr uint32_t kProtocolVersion = 1;
constexpr size_t kCrcSize = 4;
// 프로토콜이 정한 최대 길이: nanopb 기준 Envelope 219바이트 + CRC (protocol/node-udp/README.md)
constexpr size_t kMaxDatagramSize = 219 + kCrcSize;
// 반복 필드(관절별 값)의 상한. 로봇 노드는 이보다 긴 것을 디코딩하지 못한다 (protocol/node-udp/node.options)
constexpr size_t kMaxJoints = 8;

enum class DecodeResult : uint8_t {
  kOk = 0,
  kTooShort,        // CRC 4바이트도 안 됨
  kTooLong,         // 프로토콜의 최대 길이 초과
  kBadCrc,
  kDecodeFailed,    // Protobuf 디코딩 실패
  kBadVersion,      // Envelope.version != kProtocolVersion
  kWrongRobot,      // 다른 로봇 노드가 보낸 패킷
  kWrongDirection,  // 제어 서버가 받을 메시지가 아님 (State, Ack가 아니거나 body 없음)
  kCount,
};

const char* decodeResultName(DecodeResult result);

// Envelope에 CRC를 붙여 데이터그램을 만든다. 프로토콜의 최대 길이를 넘으면 false
bool encodePacket(const Envelope& envelope, std::string& out);

// 로봇 노드가 보낸 데이터그램을 검사해 out에 디코딩한다. kOk가 아니면 out의 내용은 쓰면 안 된다
DecodeResult decodePacket(const uint8_t* data, size_t len, uint32_t robotId, Envelope& out);
