#include "service/joint.h"

#include <Arduino.h>
#include <math.h>
#include <stdio.h>

namespace {

// 지령 위치가 바뀌는 최대 속도. 어떤 명령이 와도 이보다 빨리 움직이지 않는다 (임시값)
constexpr float kMaxSpeedRadPerS = 3.0f;
constexpr float kDegreePerRadian = 180.0f / float(M_PI);

}  // namespace

// 서보는 섹션 이름(name_)을 begin에서 처음 읽으므로, 이름은 생성자 본문에서 채워도 된다
Joint::Joint(StsBus& bus, DeviceConfig& config, uint32_t number)
    : config_(config), stsServo_(bus, config, name_), servo_(stsServo_) {
  snprintf(name_, sizeof(name_), "joint%lu", (unsigned long)number);
}

bool Joint::begin() {
  if (!stsServo_.begin()) return false;  // 서보 설정이 틀리다. 이유는 StsServo가 출력한다

  radPerStep_ = 2.0f * float(M_PI) / float(servo_.stepsPerTurn());
  started_ = true;
  calibrated_ = loadCalibration();
  if (!calibrated_) {
    Serial.printf("[%s] 영점·한계가 없어 토크를 켜지 않는다. 손으로 돌려 raw 값을 보고 채운다\n", name_);
  }
  return calibrated_;
}

bool Joint::loadCalibration() {
  if (!config_.load()) return false;  // 이유는 DeviceConfig가 출력한다

  uint32_t zero = 0;
  uint32_t min = 0;
  uint32_t max = 0;
  const long lo = long(servo_.minPosition());
  const long hi = long(servo_.maxPosition());
  if (!config_.getUint(name_, "zero", zero) || !config_.getUint(name_, "min", min) ||
      !config_.getUint(name_, "max", max) || long(min) < lo || long(max) > hi || min >= max || zero < min ||
      zero > max) {
    Serial.printf("[%s] 설정 %s.zero·min·max: %ld~%ld 정수이고 min ≤ zero ≤ max, min < max여야 한다\n", name_,
                  name_, lo, hi);
    return false;
  }
  zero_ = int32_t(zero);
  min_ = int32_t(min);
  max_ = int32_t(max);
  return true;
}

bool Joint::torqueOn() {
  if (!started_) {
    Serial.printf("[%s] 토크를 켜지 않았다: 서보 설정이 없다\n", name_);
    return false;
  }
  if (!calibrated_) {
    Serial.printf("[%s] 토크를 켜지 않았다: 영점·한계가 없다\n", name_);
    return false;
  }
  if (torque_) return true;

  if (!readState()) {
    Serial.printf("[%s] 토크를 켜지 않았다: 서보 위치를 읽지 못했다\n", name_);
    return false;
  }
  setpoint_ = state_.position;
  hold();

  // 서보에 남은 이전 목표로 튀지 않도록, 지금 위치를 목표로 쓴 것을 확인한 뒤 토크를 켠다
  const ServoResult goal = writeGoal();
  if (goal != ServoResult::kOk) {
    Serial.printf("[%s] 토크를 켜지 않았다: 목표 쓰기 실패 (%s)\n", name_, servoResultName(goal));
    return false;
  }
  if (!setTorque(true)) {
    setTorque(false);  // 토크 켜기가 적용됐는데 응답만 잃었을 수 있다
    return false;
  }
  torque_ = true;
  return true;
}

bool Joint::torqueOff() {
  if (!started_) {
    Serial.printf("[%s] 토크를 끄지 않았다: 서보 설정이 없다\n", name_);
    return false;
  }
  // 이미 꺼져 있다고 알고 있어도 보낸다. 재부팅 전에 켠 토크가 서보에 남아 있을 수 있다
  torque_ = false;
  return setTorque(false);
}

bool Joint::setTarget(float targetRadian, uint32_t durationMs, uint32_t nowMs) {
  if (!isfinite(targetRadian)) {
    Serial.printf("[%s] 움직이지 않았다: 목표가 유한한 수가 아니다\n", name_);
    return false;
  }
  if (!torque_) {
    Serial.printf("[%s] 움직이지 않았다: 토크가 꺼져 있다\n", name_);
    return false;
  }

  start_ = setpoint_;
  goal_ = constrain(targetRadian, toPosition(min_), toPosition(max_));
  startMs_ = nowMs;
  durationMs_ = durationMs;
  return true;
}

void Joint::hold() {
  start_ = goal_ = setpoint_;
  durationMs_ = 0;
}

void Joint::update(uint32_t nowMs, uint32_t periodMs) {
  if (!started_) return;

  readState();
  if (!torque_) return;  // 토크가 꺼진 서보에 목표를 쓰지 않는다

  const uint32_t elapsed = nowMs - startMs_;
  const float progress = elapsed >= durationMs_ ? 1.0f : float(elapsed) / float(durationMs_);
  const float desired = start_ + (goal_ - start_) * progress;
  const float maxStep = kMaxSpeedRadPerS * float(periodMs) / 1000.0f;  // 한 주기에 옮길 수 있는 지령 위치
  setpoint_ += constrain(desired - setpoint_, -maxStep, maxStep);
  writeGoal();  // 실패는 서보 쪽 통계에 남는다. 다음 주기에 다시 쓴다
}

// 응답이 없으면 마지막으로 읽은 값 대신 '-'
void Joint::printStatus() const {
  if (!started_) return;
  Serial.printf("[%s] torque=%s", name_, torque_ ? "on" : "off");
  if (torque_) Serial.printf(" set=%.1f", setpoint_ * kDegreePerRadian);
  if (state_.valid) {
    const ServoState& servo = state_.servo;
    Serial.printf(" raw=%ld", long(servo.position));
    if (calibrated_) Serial.printf(" deg=%.1f", state_.position * kDegreePerRadian);
    Serial.printf(" load=%.2f temp=%d volt=%.1f status=0x%02x", servo.load, servo.temperatureC, servo.voltage,
                  unsigned(servo.status));
  } else {
    Serial.print(" -");
  }
  Serial.printf(" | servo id=%u\n", stsServo_.id());
}

// 서보 상태를 읽는다. 응답이 없으면 false이고 state_.valid가 false가 된다
bool Joint::readState() {
  state_.valid = servo_.readState(state_.servo) == ServoResult::kOk;
  if (state_.valid) state_.position = calibrated_ ? toPosition(state_.servo.position) : 0.0f;
  return state_.valid;
}

bool Joint::setTorque(bool enable) {
  const ServoResult result = servo_.setTorque(enable);
  if (result == ServoResult::kOk) return true;
  Serial.printf("[%s] 토크 %s 실패 (%s)\n", name_, enable ? "켜기" : "끄기", servoResultName(result));
  return false;
}

// 지령 위치를 서보 목표로 쓴다
ServoResult Joint::writeGoal() {
  const long steps = long(zero_) + lroundf(setpoint_ / radPerStep_);
  return servo_.writeGoal(int32_t(constrain(steps, long(servo_.minPosition()), long(servo_.maxPosition()))));
}

// 서보 위치 [스텝] → 관절 각도 [rad]
float Joint::toPosition(int32_t steps) const { return float(steps - zero_) * radPerStep_; }
