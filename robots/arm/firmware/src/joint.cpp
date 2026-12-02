#include "joint.h"

#include <Arduino.h>
#include <math.h>

#include "sts_registers.h"

namespace {

// STS3215: 한 바퀴가 4096스텝이고, 위치 모드에서는 0~4095만 쓴다
constexpr uint16_t kMaxRaw = 4095;
constexpr float kRadPerStep = 2.0f * float(M_PI) / 4096.0f;

constexpr uint32_t kControlPeriodMs = 10;
// 지령 위치가 바뀌는 최대 속도. 어떤 명령이 와도 이보다 빨리 움직이지 않는다 (임시값)
constexpr float kMaxSpeedRadPerS = 3.0f;
constexpr float kMaxStepRad = kMaxSpeedRadPerS * kControlPeriodMs / 1000.0f;

// 제어 주기마다 한 번에 읽는 구간: 현재 위치부터 온도까지
constexpr uint8_t kStateAddress = sts::reg::kPresentPosition;
constexpr uint8_t kStateSize = sts::reg::kPresentTemperature - kStateAddress + 1;

constexpr AckResult kOk = dure_node_v1_AckResult_ACK_RESULT_OK;
constexpr AckResult kRejected = dure_node_v1_AckResult_ACK_RESULT_REJECTED;
constexpr AckResult kInvalid = dure_node_v1_AckResult_ACK_RESULT_INVALID;

}  // namespace

bool Joint::begin() {
  if (!loadConfig()) return false;

  uint8_t model[2];
  const ServoReply reply = bus_.read(id_, sts::reg::kModelNumber, model, sizeof(model));
  if (reply.result == BusResult::kOk) {
    const uint16_t modelNumber = sts::readU16(model);
    uint8_t torque = 0;
    const bool torqueRead = bus_.read(id_, sts::reg::kTorqueEnable, &torque, 1).result == BusResult::kOk;
    Serial.printf("[joint] 서보 id=%u: 모델 %u%s, 토크 %s\n", id_, modelNumber,
                  modelNumber == sts::kModelSts3215 ? "" : " (STS3215가 아니다)",
                  !torqueRead ? "?" : torque != 0 ? "켜짐" : "꺼짐");
  } else {
    // 나중에 연결해도 되도록 계속 읽는다
    Serial.printf("[joint] 서보 id=%u: 응답 없음 (%s). 배선·전원·ID를 확인한다\n", id_, busResultName(reply.result));
  }

  if (!calibrated_) Serial.println("[joint] 영점·한계가 없어 토크를 켜지 않는다. 손으로 돌려 raw 값을 보고 채운다");
  return calibrated_;
}

bool Joint::loadConfig() {
  if (!config_.load()) return false;  // 이유는 DeviceConfig가 출력한다

  uint32_t id = 0;
  if (!config_.getUint("joint", "id", id) || id > sts::kMaxId) {
    Serial.printf("[joint] 설정 joint.id: 0~%u 정수가 필요하다\n", sts::kMaxId);
    return false;
  }
  id_ = uint8_t(id);
  hasServo_ = true;

  uint32_t zero = 0;
  uint32_t min = 0;
  uint32_t max = 0;
  if (!config_.getUint("joint", "zero", zero) || !config_.getUint("joint", "min", min) ||
      !config_.getUint("joint", "max", max) || max > kMaxRaw || min >= max || zero < min || zero > max) {
    Serial.printf("[joint] 설정 joint.zero·min·max: 0~%u 정수이고 min ≤ zero ≤ max, min < max여야 한다\n", kMaxRaw);
    return true;
  }
  zero_ = uint16_t(zero);
  min_ = uint16_t(min);
  max_ = uint16_t(max);
  calibrated_ = true;
  return true;
}

AckResult Joint::torqueOn() {
  if (!calibrated_) return kRejected;
  if (torque_) return kOk;

  if (!readState()) {
    Serial.println("[joint] 토크를 켜지 않았다: 서보 위치를 읽지 못했다");
    return kRejected;
  }
  setpoint_ = state_.position;
  hold();

  // 서보에 남은 이전 목표로 튀지 않도록, 지금 위치를 목표로 쓴 것을 확인한 뒤 토크를 켠다
  const BusResult goal = writeGoal();
  if (goal != BusResult::kOk) {
    Serial.printf("[joint] 토크를 켜지 않았다: 목표 쓰기 실패 (%s)\n", busResultName(goal));
    return kRejected;
  }
  if (!writeTorque(1)) {
    writeTorque(0);  // 토크 켜기가 적용됐는데 응답만 잃었을 수 있다
    return kRejected;
  }
  torque_ = true;
  return kOk;
}

AckResult Joint::torqueOff() {
  if (!hasServo_) return kRejected;
  // 이미 꺼져 있다고 알고 있어도 보낸다. 재부팅 전에 켠 토크가 서보에 남아 있을 수 있다
  torque_ = false;
  return writeTorque(0) ? kOk : kRejected;
}

AckResult Joint::setTarget(const float* targets, size_t count, uint32_t durationMs, uint32_t nowMs) {
  if (count != 1 || !isfinite(targets[0])) return kInvalid;
  if (!torque_) return kRejected;

  start_ = setpoint_;
  goal_ = constrain(targets[0], minPosition(), maxPosition());
  startMs_ = nowMs;
  durationMs_ = durationMs;
  return kOk;
}

void Joint::hold() {
  start_ = goal_ = setpoint_;
  durationMs_ = 0;
}

void Joint::update(uint32_t nowMs) {
  if (!hasServo_ || nowMs - lastTickMs_ < kControlPeriodMs) return;
  lastTickMs_ = nowMs;

  readState();
  if (!torque_) return;  // 토크가 꺼진 서보에 목표를 쓰지 않는다

  const uint32_t elapsed = nowMs - startMs_;
  const float progress = elapsed >= durationMs_ ? 1.0f : float(elapsed) / float(durationMs_);
  const float desired = start_ + (goal_ - start_) * progress;
  setpoint_ += constrain(desired - setpoint_, -kMaxStepRad, kMaxStepRad);
  writeGoal();  // 실패는 버스 통계에 남는다. 다음 주기에 다시 쓴다
}

// 서보 상태를 읽는다. 응답이 없으면 false이고 state_.valid가 false가 된다
bool Joint::readState() {
  uint8_t data[kStateSize];
  const ServoReply reply = bus_.read(id_, kStateAddress, data, kStateSize);
  state_.valid = reply.result == BusResult::kOk;
  if (!state_.valid) return false;

  state_.raw = sts::decodeSignMagnitude(sts::readU16(data + sts::reg::kPresentPosition - kStateAddress), 15);
  state_.position = calibrated_ ? float(state_.raw - zero_) * kRadPerStep : 0.0f;
  state_.load = sts::decodeSignMagnitude(sts::readU16(data + sts::reg::kPresentLoad - kStateAddress), 10) / 1000.0f;
  state_.voltageDv = data[sts::reg::kPresentVoltage - kStateAddress];
  state_.temperatureC = data[sts::reg::kPresentTemperature - kStateAddress];
  state_.status = reply.status;
  return true;
}

// 토크 켬(1)·끔(0)을 쓰고 응답을 확인한다
bool Joint::writeTorque(uint8_t enable) {
  const ServoReply reply = bus_.write(id_, sts::reg::kTorqueEnable, &enable, 1);
  if (reply.result == BusResult::kOk) return true;
  Serial.printf("[joint] 토크 %s 실패 (%s)\n", enable ? "켜기" : "끄기", busResultName(reply.result));
  return false;
}

// 지령 위치를 서보 목표로 쓴다
BusResult Joint::writeGoal() {
  const long raw = long(zero_) + lroundf(setpoint_ / kRadPerStep);
  uint8_t goal[2];
  sts::writeU16(goal, uint16_t(constrain(raw, 0L, long(kMaxRaw))));
  return bus_.write(id_, sts::reg::kGoalPosition, goal, sizeof(goal)).result;
}

float Joint::minPosition() const { return float(int(min_) - int(zero_)) * kRadPerStep; }

float Joint::maxPosition() const { return float(int(max_) - int(zero_)) * kRadPerStep; }
