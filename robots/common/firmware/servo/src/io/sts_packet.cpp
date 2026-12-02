#include "io/sts_packet.h"

#include <string.h>

namespace sts {
namespace {

// ID부터 체크섬 바로 앞까지 더한 값의 보수
uint8_t checksum(const uint8_t* packet, size_t size) {
  uint8_t sum = 0;
  for (size_t i = 2; i + 1 < size; ++i) sum += packet[i];
  return uint8_t(~sum);
}

// 헤더·ID·LEN·명령 코드를 채운다. 파라미터는 out + 5부터 채운다
void writeHeader(uint8_t* out, uint8_t id, Instruction instruction, size_t paramSize) {
  out[0] = 0xFF;
  out[1] = 0xFF;
  out[2] = id;
  out[3] = uint8_t(paramSize + 2);
  out[4] = uint8_t(instruction);
}

// 파라미터를 다 채운 뒤 체크섬을 붙이고 전체 길이를 돌려준다
size_t finish(uint8_t* out, size_t paramSize) {
  const size_t size = paramSize + kOverhead;
  out[size - 1] = checksum(out, size);
  return size;
}

}  // namespace

size_t buildRead(uint8_t id, uint8_t address, uint8_t length, uint8_t* out) {
  // 응답도 kMaxPacketSize 안에 들어와야 한다
  if (id > kMaxId || length == 0 || length > kMaxParamSize) return 0;
  writeHeader(out, id, Instruction::kRead, 2);
  out[5] = address;
  out[6] = length;
  return finish(out, 2);
}

size_t buildWrite(uint8_t id, uint8_t address, const uint8_t* data, uint8_t length, uint8_t* out) {
  const size_t paramSize = 1 + size_t(length);
  if (id > kMaxId || length == 0 || paramSize > kMaxParamSize) return 0;
  writeHeader(out, id, Instruction::kWrite, paramSize);
  out[5] = address;
  memcpy(out + 6, data, length);
  return finish(out, paramSize);
}

FrameParser::Result FrameParser::push(uint8_t byte) {
  switch (state_) {
    case State::kHeader1:
      if (byte == 0xFF) state_ = State::kHeader2;
      return Result::kPending;

    case State::kHeader2:
      state_ = byte == 0xFF ? State::kId : State::kHeader1;
      return Result::kPending;

    case State::kId:
      if (byte == 0xFF) return Result::kPending;  // 헤더 앞에 0xFF가 더 붙어 있다
      frame_[0] = 0xFF;
      frame_[1] = 0xFF;
      frame_[2] = byte;
      state_ = State::kLength;
      return Result::kPending;

    case State::kLength:
      if (byte < 2 || size_t(byte) + 4 > kMaxPacketSize) {
        state_ = State::kHeader1;
        return Result::kBadLength;
      }
      frame_[3] = byte;
      size_ = 4;
      expected_ = size_t(byte) + 4;
      state_ = State::kBody;
      return Result::kPending;

    case State::kBody:
      frame_[size_++] = byte;
      if (size_ < expected_) return Result::kPending;
      state_ = State::kHeader1;
      return frame_[size_ - 1] == checksum(frame_, size_) ? Result::kFrame : Result::kBadChecksum;
  }
  return Result::kPending;
}

}  // namespace sts
