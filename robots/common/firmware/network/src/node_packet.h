#pragma once

// 노드 UDP 데이터그램 해석. 형식의 단일 출처는 protocol/node-udp.
//   데이터그램 1개 = [Envelope 인코딩 바이트][CRC-32, 4바이트 little-endian]
// 아두이노에 의존하지 않는다.

#include <stddef.h>
#include <stdint.h>

#include "node.pb.h"

using Envelope = dure_node_v1_Envelope;

constexpr uint32_t kProtocolVersion = 1;
constexpr size_t kCrcSize = 4;
constexpr size_t kMaxDatagramSize = dure_node_v1_Envelope_size + kCrcSize;

enum class DecodeResult : uint8_t {
  kOk = 0,
  kTooShort,        // CRC 4바이트도 안 됨
  kTooLong,         // Envelope 최대 길이 초과
  kBadCrc,
  kDecodeFailed,    // Protobuf 디코딩 실패 (반복 필드 상한 초과 포함)
  kBadVersion,      // Envelope.version != kProtocolVersion
  kWrongRobot,      // 다른 로봇 앞으로 온 패킷
  kWrongDirection,  // 노드가 받을 메시지가 아님 (State, Ack, body 없음)
  kCount,
};

const char* decodeResultName(DecodeResult result);

// 데이터그램을 검사해 out에 디코딩한다. kOk가 아니면 out의 내용은 쓰면 안 된다
DecodeResult decodePacket(const uint8_t* data, size_t len, uint32_t robotId, Envelope& out);
