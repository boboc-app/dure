#include "service/node_link.h"

namespace {

namespace pb = dure::node::v1;

// EStop을 연달아 보내는 횟수와 간격. 프로토콜은 "여러 번 연달아"까지만 정했다 (임시값).
// 이만큼 보낸 뒤에도 ESTOP이 확인되지 않으면 Heartbeat 주기로 계속 보낸다
constexpr int kEstopSendCount = 5;
constexpr auto kEstopInterval = std::chrono::milliseconds(10);

}  // namespace

bool NodeLink::begin(std::string& error) {
  // cmd_id는 실행할 때마다 다른 값에서 시작한다 (tools와 같은 방식). 로봇 노드는 마지막 cmd_id를 기억해
  // 같은 번호를 재전송으로 보므로, 링크만 다시 시작해 1부터 매기면 새 명령이 적용되지 않을 수 있다
  const auto sinceEpoch = std::chrono::system_clock::now().time_since_epoch();
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(sinceEpoch).count();
  nextCmdId_ = uint32_t(ms % UINT32_MAX) + 1;
  return socket_.open(config_.host, config_.port, error);
}

void NodeLink::update(Clock::time_point now) {
  if (estopPending()) {
    // 비상정지를 거는 중에는 EStop만 보낸다. Heartbeat 자리도 EStop이 채운다
    const bool burst = estopRemaining_ > 0;
    if (now - *lastSentAt_ < (burst ? kEstopInterval : config_.heartbeatPeriod)) return;
    if (burst) --estopRemaining_;
    Envelope envelope;
    envelope.mutable_estop();
    send(envelope, now);
    return;
  }
  updateReliable(now);
  if (lastSentAt_ && now - *lastSentAt_ < config_.heartbeatPeriod) return;
  Envelope envelope;
  envelope.mutable_heartbeat();
  send(envelope, now);
}

void NodeLink::estop(Clock::time_point now) {
  // 먼저 요청된 Reliable 명령은 그만 보낸다. 남겨 두면 줄에 있던 ESTOP_RELEASE가 이 비상정지를 풀 수 있다
  while (!reliable_.empty()) finishReliable(false, pb::ACK_RESULT_UNSPECIFIED);
  estopRemaining_ = kEstopSendCount - 1;  // 진행 중이던 것이 있으면 처음부터 다시 센다
  estopConfirmed_ = false;
  Envelope envelope;
  envelope.mutable_estop();
  send(envelope, now);
}

bool NodeLink::streamSetpoint(const float* targets, size_t count, uint32_t durationMs, Clock::time_point now) {
  if (count > kMaxJoints) return false;
  if (estopPending()) return false;
  Envelope envelope;
  pb::StreamSetpoint* setpoint = envelope.mutable_stream_setpoint();
  setpoint->mutable_targets()->Add(targets, targets + count);
  setpoint->set_duration_ms(durationMs);
  send(envelope, now);
  return true;
}

uint32_t NodeLink::command(pb::CommandKind kind) {
  Reliable reliable;
  reliable.cmdId = takeCmdId();
  if (refuseReliable(reliable.cmdId)) return reliable.cmdId;
  pb::Command* command = reliable.envelope.mutable_command();
  command->set_cmd_id(reliable.cmdId);
  command->set_kind(kind);
  reliable_.push_back(std::move(reliable));
  return reliable_.back().cmdId;
}

uint32_t NodeLink::moveTo(const float* targets, size_t count, uint32_t durationMs) {
  Reliable reliable;
  reliable.cmdId = takeCmdId();
  if (refuseReliable(reliable.cmdId)) return reliable.cmdId;
  pb::MoveTo* moveTo = reliable.envelope.mutable_move_to();
  moveTo->set_cmd_id(reliable.cmdId);
  moveTo->mutable_targets()->Add(targets, targets + count);
  moveTo->set_duration_ms(durationMs);
  reliable_.push_back(std::move(reliable));
  return reliable_.back().cmdId;
}

// MoveTo와 Command가 함께 쓰는 번호를 하나 매긴다 (0 = 없음은 건너뛴다)
uint32_t NodeLink::takeCmdId() {
  const uint32_t cmdId = nextCmdId_++;
  if (nextCmdId_ == 0) nextCmdId_ = 1;
  return cmdId;
}

// 비상정지를 거는 중이면 명령을 받지 않는다. 결과는 "Ack를 받지 못했다"로 바로 나온다
bool NodeLink::refuseReliable(uint32_t cmdId) {
  if (!estopPending()) return false;
  ReliableResult refused;
  refused.cmdId = cmdId;
  results_.push_back(refused);
  return true;
}

bool NodeLink::takeResult(ReliableResult& out) {
  if (results_.empty()) return false;
  out = results_.front();
  results_.pop_front();
  return true;
}

bool NodeLink::receive(Envelope& out, Clock::time_point now) {
  size_t length = 0;
  // 버퍼보다 긴 데이터그램은 버퍼 크기만큼 잘려서 돌아온다 → kTooLong
  while (socket_.receive(buf_, sizeof(buf_), length)) {
    const DecodeResult result = decodePacket(buf_, length, config_.robotId, out);
    ++counts_[size_t(result)];
    if (result != DecodeResult::kOk) continue;
    if (out.body_case() == Envelope::kAck) {
      // 기다리는 명령의 Ack만 받는다. 이미 끝난 명령의 Ack(늦게 왔거나 재전송에 대한 것)는 버린다
      const bool waiting = !reliable_.empty() && reliableSends_ > 0;
      if (waiting && out.ack().cmd_id() == reliable_.front().cmdId) finishReliable(true, out.ack().result());
      continue;
    }
    lastStateAt_ = now;
    // EStop에는 Ack가 없어, 걸렸는지는 State로 확인한다
    if (out.state().safety_state() == pb::SAFETY_STATE_ESTOP) estopConfirmed_ = true;
    return true;
  }
  return false;
}

bool NodeLink::connected(Clock::time_point now) const {
  return lastStateAt_ && now - *lastStateAt_ < config_.linkTimeout;
}

// 맨 앞 Reliable 명령을 보낸다. Ack가 없으면 간격을 두고 다시 보내고, 횟수를 다 채우면 Ack를 받지 못한 것으로 끝낸다
void NodeLink::updateReliable(Clock::time_point now) {
  if (reliable_.empty()) return;
  if (reliableSends_ > 0) {
    if (now - reliableSentAt_ < config_.retryInterval) return;
    if (reliableSends_ > config_.retryCount) {
      finishReliable(false, pb::ACK_RESULT_UNSPECIFIED);
      if (reliable_.empty()) return;
    }
  }
  send(reliable_.front().envelope, now);  // 다시 보낼 때도 cmd_id는 그대로이고 seq만 새로 매긴다
  ++reliableSends_;
  reliableSentAt_ = now;
}

void NodeLink::finishReliable(bool acked, pb::AckResult result) {
  ReliableResult finished;
  finished.cmdId = reliable_.front().cmdId;
  finished.acked = acked;
  finished.result = result;
  results_.push_back(finished);
  reliable_.pop_front();
  reliableSends_ = 0;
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
