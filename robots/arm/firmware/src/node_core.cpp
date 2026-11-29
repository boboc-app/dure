#include "node_core.h"

#include <cmath>

#include "dure/node_protocol.h"

namespace dure {

// ---------- Interpolator ----------

void Interpolator::retarget(const float* start, const float* goal, size_t n, uint64_t duration_us,
                            uint64_t now_us) {
  n_ = n;
  for (size_t i = 0; i < n; ++i) {
    start_[i] = start[i];
    goal_[i] = goal[i];
  }
  t0_us_ = now_us;
  duration_us_ = duration_us;
}

void Interpolator::hold(const float* current, size_t n, uint64_t now_us) {
  retarget(current, current, n, 0, now_us);
}

void Interpolator::sample(uint64_t now_us, float* out) const {
  float a = 1.0f;
  if (duration_us_ > 0 && now_us - t0_us_ < duration_us_) {
    a = static_cast<float>(now_us - t0_us_) / static_cast<float>(duration_us_);
  }
  for (size_t i = 0; i < n_; ++i) out[i] = start_[i] + (goal_[i] - start_[i]) * a;
}

// ---------- NodeCore ----------

NodeCore::NodeCore(uint32_t robot_id, const JointSpec* joints, size_t n, uint32_t command_timeout_ms)
    : robot_id_(robot_id),
      joints_(joints),
      n_(n < kMaxJoints ? n : kMaxJoints),
      timeout_us_(static_cast<uint64_t>(command_timeout_ms) * 1000u) {
  resetLink();
  interp_.hold(measured_, n_, 0);
}

void NodeCore::resetLink() {
  has_seq_ = false;
  last_seq_ = 0;
  last_cmd_id_ = 0;
  for (auto& a : acks_) a = {0, dure_node_v1_AckResult_ACK_RESULT_UNSPECIFIED};
  ack_next_ = 0;
}

void NodeCore::setMeasured(const float* positions) {
  for (size_t i = 0; i < n_; ++i) measured_[i] = positions[i];
  if (!torque_) {
    // 토크가 꺼져 있으면 손으로 움직인 위치를 그대로 따라간다
    for (size_t i = 0; i < n_; ++i) setpoint_[i] = measured_[i];
  }
}

bool NodeCore::accepts(const dure_node_v1_Envelope& env) const {
  return env.version == kProtocolVersion && env.robot_id == robot_id_;
}

bool NodeCore::handle(const dure_node_v1_Envelope& env, uint64_t now_us, dure_node_v1_Envelope* reply) {
  if (!accepts(env)) return false;
  advance(now_us);
  has_rx_ = true;
  last_rx_us_ = now_us;
  if (safety_ == dure_node_v1_SafetyState_SAFETY_STATE_TIMEOUT) {
    safety_ = dure_node_v1_SafetyState_SAFETY_STATE_ACTIVE;
    interp_.hold(measured_, n_, now_us);
  }

  const Delivery delivery = deliveryOf(env.which_body);
  const bool stale = has_seq_ && !seqNewer(env.seq, last_seq_);
  if (!stale) {
    has_seq_ = true;
    last_seq_ = env.seq;
  }

  switch (delivery) {
    case Delivery::kEStop:
      enterEStop(now_us);
      return false;
    case Delivery::kStream:
      if (!stale && env.which_body == dure_node_v1_Envelope_stream_setpoint_tag) {
        onStreamSetpoint(env.body.stream_setpoint, now_us);
      }
      return false;
    case Delivery::kReliable:
      if (env.which_body == dure_node_v1_Envelope_move_to_tag) {
        return reliable(env.body.move_to.cmd_id, env, now_us, reply);
      }
      if (env.which_body == dure_node_v1_Envelope_command_tag) {
        return reliable(env.body.command.cmd_id, env, now_us, reply);
      }
      return false;  // Ack는 노드 → 서버 방향이라 무시
    default:
      return false;
  }
}

bool NodeCore::reliable(uint32_t cmd_id, const dure_node_v1_Envelope& env, uint64_t now_us,
                        dure_node_v1_Envelope* reply) {
  if (cmd_id == 0) {
    makeAck(0, dure_node_v1_AckResult_ACK_RESULT_INVALID, now_us, reply);
    return true;
  }
  for (const auto& a : acks_) {
    if (a.cmd_id == cmd_id) {  // 재전송: 다시 적용하지 않고 기억한 Ack만 보냄
      makeAck(cmd_id, a.result, now_us, reply);
      return true;
    }
  }
  if (last_cmd_id_ != 0 && !seqNewer(cmd_id, last_cmd_id_)) {
    return false;  // 이미 지나간 명령인데 Ack도 잊음 → 무시
  }

  const dure_node_v1_AckResult result = env.which_body == dure_node_v1_Envelope_move_to_tag
                                            ? onMoveTo(env.body.move_to, now_us)
                                            : onCommand(env.body.command, now_us);
  last_cmd_id_ = cmd_id;
  acks_[ack_next_] = {cmd_id, result};
  ack_next_ = (ack_next_ + 1) % kAckMemory;
  makeAck(cmd_id, result, now_us, reply);
  return true;
}

bool NodeCore::validTargets(const float* targets, pb_size_t count) const {
  if (count != n_) return false;
  for (size_t i = 0; i < n_; ++i) {
    if (!std::isfinite(targets[i])) return false;
  }
  return true;
}

void NodeCore::retarget(const float* targets, uint32_t duration_ms, uint64_t now_us) {
  // 진행 중인 목표 위치(setpoint)에서 이어서 보간한다. 스트리밍 중 끊김을 막기 위함
  float goal[kMaxJoints];
  uint64_t duration_us = static_cast<uint64_t>(duration_ms) * 1000u;
  for (size_t i = 0; i < n_; ++i) {
    goal[i] = joints_[i].clamp(targets[i]);
    // 속도 제한: 가장 느린 관절에 맞춰 보간 시간을 늘린다 (동시 도착 유지)
    const float needed_s = std::fabs(goal[i] - setpoint_[i]) / joints_[i].max_vel_rad_s;
    const uint64_t needed_us = static_cast<uint64_t>(needed_s * 1e6f);
    if (needed_us > duration_us) duration_us = needed_us;
  }
  interp_.retarget(setpoint_, goal, n_, duration_us, now_us);
}

void NodeCore::onStreamSetpoint(const dure_node_v1_StreamSetpoint& sp, uint64_t now_us) {
  if (safety_ != dure_node_v1_SafetyState_SAFETY_STATE_ACTIVE) return;
  if (!validTargets(sp.targets, sp.targets_count)) return;
  if (cmd_status_ == dure_node_v1_CmdStatus_CMD_STATUS_RUNNING) {
    cmd_status_ = dure_node_v1_CmdStatus_CMD_STATUS_PREEMPTED;
  }
  retarget(sp.targets, sp.duration_ms, now_us);
}

dure_node_v1_AckResult NodeCore::onMoveTo(const dure_node_v1_MoveTo& m, uint64_t now_us) {
  if (!validTargets(m.targets, m.targets_count)) return dure_node_v1_AckResult_ACK_RESULT_INVALID;
  if (safety_ != dure_node_v1_SafetyState_SAFETY_STATE_ACTIVE) {
    return dure_node_v1_AckResult_ACK_RESULT_REJECTED;
  }
  cmd_id_ = m.cmd_id;
  cmd_status_ = dure_node_v1_CmdStatus_CMD_STATUS_RUNNING;
  retarget(m.targets, m.duration_ms, now_us);
  return dure_node_v1_AckResult_ACK_RESULT_OK;
}

dure_node_v1_AckResult NodeCore::onCommand(const dure_node_v1_Command& c, uint64_t now_us) {
  switch (c.kind) {
    case dure_node_v1_CommandKind_COMMAND_KIND_TORQUE_ON:
      if (safety_ == dure_node_v1_SafetyState_SAFETY_STATE_ESTOP ||
          safety_ == dure_node_v1_SafetyState_SAFETY_STATE_FAULT) {
        return dure_node_v1_AckResult_ACK_RESULT_REJECTED;
      }
      if (safety_ == dure_node_v1_SafetyState_SAFETY_STATE_IDLE) {
        // 지금 있는 자리를 목표로 잡고 토크를 켠다 (튀지 않도록)
        for (size_t i = 0; i < n_; ++i) setpoint_[i] = measured_[i];
        interp_.hold(measured_, n_, now_us);
        torque_ = true;
        safety_ = dure_node_v1_SafetyState_SAFETY_STATE_ACTIVE;
      }
      return dure_node_v1_AckResult_ACK_RESULT_OK;

    case dure_node_v1_CommandKind_COMMAND_KIND_TORQUE_OFF:
      stopMotion(now_us);
      torque_ = false;
      if (safety_ == dure_node_v1_SafetyState_SAFETY_STATE_ACTIVE ||
          safety_ == dure_node_v1_SafetyState_SAFETY_STATE_FAULT) {
        safety_ = dure_node_v1_SafetyState_SAFETY_STATE_IDLE;
      }
      return dure_node_v1_AckResult_ACK_RESULT_OK;

    case dure_node_v1_CommandKind_COMMAND_KIND_ESTOP_RELEASE:
      if (safety_ == dure_node_v1_SafetyState_SAFETY_STATE_ESTOP) {
        interp_.hold(measured_, n_, now_us);
        safety_ = torque_ ? dure_node_v1_SafetyState_SAFETY_STATE_ACTIVE
                          : dure_node_v1_SafetyState_SAFETY_STATE_IDLE;
      }
      return dure_node_v1_AckResult_ACK_RESULT_OK;

    default:
      return dure_node_v1_AckResult_ACK_RESULT_INVALID;
  }
}

void NodeCore::stopMotion(uint64_t now_us) {
  // 멈출 때는 실제 위치에서 버틴다
  interp_.hold(measured_, n_, now_us);
  for (size_t i = 0; i < n_; ++i) setpoint_[i] = measured_[i];
  if (cmd_status_ == dure_node_v1_CmdStatus_CMD_STATUS_RUNNING) {
    cmd_status_ = dure_node_v1_CmdStatus_CMD_STATUS_FAILED;
  }
}

void NodeCore::enterEStop(uint64_t now_us) {
  stopMotion(now_us);  // 토크는 그대로: 켜져 있었으면 그 자리에서 버틴다
  safety_ = dure_node_v1_SafetyState_SAFETY_STATE_ESTOP;
}

void NodeCore::fault(uint64_t now_us) {
  stopMotion(now_us);
  torque_ = false;
  safety_ = dure_node_v1_SafetyState_SAFETY_STATE_FAULT;
}

void NodeCore::tick(uint64_t now_us) {
  if (safety_ == dure_node_v1_SafetyState_SAFETY_STATE_ACTIVE && has_rx_ &&
      now_us - last_rx_us_ > timeout_us_) {
    stopMotion(now_us);
    safety_ = dure_node_v1_SafetyState_SAFETY_STATE_TIMEOUT;
  }
  advance(now_us);
}

void NodeCore::advance(uint64_t now_us) {
  if (!torque_) return;
  if (safety_ != dure_node_v1_SafetyState_SAFETY_STATE_ACTIVE &&
      safety_ != dure_node_v1_SafetyState_SAFETY_STATE_TIMEOUT) {
    return;
  }
  interp_.sample(now_us, setpoint_);
  if (cmd_status_ == dure_node_v1_CmdStatus_CMD_STATUS_RUNNING && interp_.done(now_us)) {
    cmd_status_ = dure_node_v1_CmdStatus_CMD_STATUS_DONE;
  }
}

void NodeCore::initEnvelope(uint64_t now_us, dure_node_v1_Envelope* out) {
  *out = dure_node_v1_Envelope_init_zero;
  out->version = kProtocolVersion;
  out->robot_id = robot_id_;
  out->seq = ++tx_seq_;
  out->timestamp_us = now_us;
}

void NodeCore::makeAck(uint32_t cmd_id, dure_node_v1_AckResult result, uint64_t now_us,
                       dure_node_v1_Envelope* out) {
  initEnvelope(now_us, out);
  out->which_body = dure_node_v1_Envelope_ack_tag;
  out->body.ack.cmd_id = cmd_id;
  out->body.ack.result = result;
}

void NodeCore::makeState(uint64_t now_us, dure_node_v1_Envelope* out) {
  initEnvelope(now_us, out);
  out->which_body = dure_node_v1_Envelope_state_tag;
  dure_node_v1_State& s = out->body.state;
  s.positions_count = static_cast<pb_size_t>(n_);
  for (size_t i = 0; i < n_; ++i) s.positions[i] = measured_[i];
  s.safety_state = safety_;
  s.cmd_id = cmd_id_;
  s.cmd_status = cmd_status_;
}

}  // namespace dure
