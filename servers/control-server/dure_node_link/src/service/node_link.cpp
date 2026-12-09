#include "service/node_link.h"

namespace {

// EStop을 보내는 횟수와 간격. 프로토콜은 "여러 번 연달아"까지만 정했다 (임시값)
constexpr int kEstopSendCount = 5;
constexpr auto kEstopInterval = std::chrono::milliseconds(10);

}  // namespace

bool NodeLink::begin(std::string& error) { return socket_.open(config_.host, config_.port, error); }

void NodeLink::update(Clock::time_point now) {
  if (estopRemaining_ > 0) {
    if (now - *lastSentAt_ < kEstopInterval) return;
    --estopRemaining_;
    Envelope envelope;
    envelope.mutable_estop();
    send(envelope, now);
    return;
  }
  if (lastSentAt_ && now - *lastSentAt_ < config_.heartbeatPeriod) return;
  Envelope envelope;
  envelope.mutable_heartbeat();
  send(envelope, now);
}

void NodeLink::estop(Clock::time_point now) {
  estopRemaining_ = kEstopSendCount - 1;  // 진행 중이던 것이 있으면 처음부터 다시 센다
  Envelope envelope;
  envelope.mutable_estop();
  send(envelope, now);
}

bool NodeLink::receive(Envelope& out, Clock::time_point now) {
  size_t length = 0;
  // 버퍼보다 긴 데이터그램은 버퍼 크기만큼 잘려서 돌아온다 → kTooLong
  while (socket_.receive(buf_, sizeof(buf_), length)) {
    const DecodeResult result = decodePacket(buf_, length, config_.robotId, out);
    ++counts_[size_t(result)];
    if (result != DecodeResult::kOk) continue;
    if (out.body_case() != Envelope::kState) continue;  // Ack는 Reliable 전송을 넣을 때 처리한다
    lastStateAt_ = now;
    return true;
  }
  return false;
}

bool NodeLink::connected(Clock::time_point now) const {
  return lastStateAt_ && now - *lastStateAt_ < config_.linkTimeout;
}

// 봉투를 채워 보낸다. 보내지 못해도 따로 다시 보내지 않는다 (Heartbeat는 다음 주기에 또 보낸다)
void NodeLink::send(Envelope& envelope, Clock::time_point now) {
  envelope.set_version(kProtocolVersion);
  envelope.set_robot_id(config_.robotId);
  envelope.set_seq(++seq_);
  envelope.set_timestamp_us(
      uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()).count()));
  if (encodePacket(envelope, packet_)) {
    socket_.send(reinterpret_cast<const uint8_t*>(packet_.data()), packet_.size());
  }
  lastSentAt_ = now;
}
