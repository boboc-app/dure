#include "sts_bus.h"

#include <Arduino.h>
#include <string.h>

namespace {

// 서보가 명령을 받고 응답을 시작하기까지 기다리는 시간.
// STS3215의 공장 기본 응답 지연(Return_Delay_Time 250 = 500us)에 여유를 둔다
constexpr uint32_t kReplyLatencyUs = 1000;

bool expired(uint32_t deadlineUs) { return int32_t(micros() - deadlineUs) >= 0; }

}  // namespace

const char* busResultName(BusResult result) {
  switch (result) {
    case BusResult::kOk: return "ok";
    case BusResult::kTimeout: return "timeout";
    case BusResult::kCorrupt: return "corrupt";
    case BusResult::kBadRequest: return "bad_request";
    default: return "?";
  }
}

void StsBus::begin(uint32_t baud, int8_t rxPin, int8_t txPin) {
  serial_.begin(baud, SERIAL_8N1, rxPin, txPin);
  byteTimeUs_ = (10 * 1000000 + baud - 1) / baud;  // 시작·정지 비트를 포함해 바이트당 10비트
}

ServoReply StsBus::read(uint8_t id, uint8_t address, uint8_t* data, uint8_t length) {
  txSize_ = sts::buildRead(id, address, length, tx_);
  if (txSize_ == 0) return record(BusResult::kBadRequest);
  send();
  return receiveReply(id, length, data);
}

ServoReply StsBus::write(uint8_t id, uint8_t address, const uint8_t* data, uint8_t length) {
  txSize_ = sts::buildWrite(id, address, data, length, tx_);
  if (txSize_ == 0) return record(BusResult::kBadRequest);
  send();
  return receiveReply(id, 0, nullptr);
}

// tx_를 보낸다. 다 보낼 때까지 기다리므로 응답 대기 시간은 이 뒤부터 잰다
void StsBus::send() {
  // 이전 명령에 늦게 온 응답과 받다 만 프레임을 버린다
  while (serial_.available() > 0) {
    if (serial_.read(rx_, sizeof(rx_)) == 0) break;
  }
  rxPos_ = rxSize_ = 0;
  parser_.reset();

  serial_.write(tx_, txSize_);
  serial_.flush();
}

bool StsBus::readByte(uint32_t deadlineUs, uint8_t& out) {
  while (rxPos_ == rxSize_) {
    if (expired(deadlineUs)) return false;
    const int available = serial_.available();
    if (available > 0) {
      rxSize_ = serial_.read(rx_, min(size_t(available), sizeof(rx_)));
      rxPos_ = 0;
    }
  }
  out = rx_[rxPos_++];
  return true;
}

// deadline까지 에코가 아닌 프레임 하나를 받는다. 깨진 프레임을 보면 sawCorrupt를 세운다
bool StsBus::receiveFrame(uint32_t deadlineUs, bool& sawCorrupt) {
  uint8_t byte;
  while (readByte(deadlineUs, byte)) {
    switch (parser_.push(byte)) {
      case sts::FrameParser::Result::kPending:
        break;
      case sts::FrameParser::Result::kFrame:
        // 에코: 보낸 명령과 바이트가 같은 프레임. 2바이트 읽기의 에코는 응답과 모양·체크섬까지 같아서
        // 걸러내지 않으면 엉뚱한 값을 읽은 것으로 받아들인다
        if (parser_.size() == txSize_ && memcmp(parser_.bytes(), tx_, txSize_) == 0) break;
        return true;
      case sts::FrameParser::Result::kBadLength:
      case sts::FrameParser::Result::kBadChecksum:
        sawCorrupt = true;
        break;
    }
  }
  return false;
}

// 서보 id의 응답(데이터 length바이트)을 기다린다. data가 nullptr이면 데이터는 버린다
ServoReply StsBus::receiveReply(uint8_t id, uint8_t length, uint8_t* data) {
  const uint32_t deadlineUs = micros() + kReplyLatencyUs + uint32_t(sts::kOverhead + length) * byteTimeUs_;
  bool sawCorrupt = false;
  while (receiveFrame(deadlineUs, sawCorrupt)) {
    if (parser_.id() != id) continue;  // 다른 서보가 보낸 프레임
    if (parser_.paramSize() != length) {
      sawCorrupt = true;
      continue;
    }
    if (data != nullptr) memcpy(data, parser_.params(), length);
    return record(BusResult::kOk, parser_.status());
  }
  return record(sawCorrupt ? BusResult::kCorrupt : BusResult::kTimeout);
}

ServoReply StsBus::record(BusResult result, uint8_t status) {
  ++counts_[size_t(result)];
  return {result, status};
}
