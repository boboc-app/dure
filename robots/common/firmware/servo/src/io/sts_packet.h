#pragma once

// Feetech STS 시리즈 서보의 패킷. 아두이노에 의존하지 않는다.
//   명령: [0xFF 0xFF][ID][LEN][명령 코드][파라미터...][체크섬]
//   응답: [0xFF 0xFF][ID][LEN][상태 비트][데이터...][체크섬]
//   LEN = 파라미터(데이터) 바이트 수 + 2
//   체크섬 = ~(ID + LEN + 명령 코드/상태 비트 + 파라미터...)의 하위 8비트
// 여러 바이트 값은 little-endian이다 (STS 시리즈 기준. SCS 시리즈는 big-endian이라 다르다).

#include <stddef.h>
#include <stdint.h>

namespace sts {

constexpr uint8_t kMaxId = 0xFD;  // 0xFE는 브로드캐스트

// 이 크기를 넘는 패킷은 만들지 않고, 받으면 깨진 것으로 본다
constexpr size_t kMaxPacketSize = 64;
constexpr size_t kOverhead = 6;  // 헤더 2 + ID + LEN + 명령 코드/상태 비트 + 체크섬
constexpr size_t kMaxParamSize = kMaxPacketSize - kOverhead;

enum class Instruction : uint8_t {
  kRead = 0x02,
  kWrite = 0x03,
};

// 패킷을 out(kMaxPacketSize바이트)에 만들고 길이를 돌려준다. 인자가 틀리거나 너무 길면 0
size_t buildRead(uint8_t id, uint8_t address, uint8_t length, uint8_t* out);
size_t buildWrite(uint8_t id, uint8_t address, const uint8_t* data, uint8_t length, uint8_t* out);

// 받은 바이트를 하나씩 넣어 프레임을 찾는다. 헤더(0xFF 0xFF) 앞의 잡음은 건너뛴다.
// 프레임은 응답이든 명령이든 같은 형식이라, 어댑터가 되돌려 준 명령(에코)도 프레임으로 나온다.
class FrameParser {
 public:
  enum class Result : uint8_t {
    kPending,      // 아직 프레임이 끝나지 않음
    kFrame,        // 체크섬까지 맞는 프레임 하나를 받음
    kBadLength,    // LEN이 범위를 벗어남
    kBadChecksum,
  };

  // kFrame 외의 결과를 돌려준 뒤에는 다음 헤더를 찾는다
  Result push(uint8_t byte);
  void reset() { state_ = State::kHeader1; }

  // 마지막 kFrame의 내용. 다음 push 전까지만 유효하다
  uint8_t id() const { return frame_[2]; }
  uint8_t status() const { return frame_[4]; }  // 응답의 상태 비트 (명령이면 명령 코드)
  const uint8_t* params() const { return frame_ + 5; }
  size_t paramSize() const { return size_ - kOverhead; }
  const uint8_t* bytes() const { return frame_; }  // 헤더부터 체크섬까지
  size_t size() const { return size_; }

 private:
  enum class State : uint8_t { kHeader1, kHeader2, kId, kLength, kBody };

  State state_ = State::kHeader1;
  uint8_t frame_[kMaxPacketSize];
  size_t size_ = 0;
  size_t expected_ = 0;
};

inline uint16_t readU16(const uint8_t* p) { return uint16_t(p[0] | (p[1] << 8)); }

inline void writeU16(uint8_t* p, uint16_t value) {
  p[0] = uint8_t(value);
  p[1] = uint8_t(value >> 8);
}

// STS의 부호 있는 값: signBit가 부호(1 = 음수)이고 그 아래 비트가 크기다 (2의 보수가 아님)
inline int16_t decodeSignMagnitude(uint16_t raw, uint8_t signBit) {
  const int16_t magnitude = int16_t(raw & ((1u << signBit) - 1));
  return (raw >> signBit) & 1 ? int16_t(-magnitude) : magnitude;
}

}  // namespace sts
