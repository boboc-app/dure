#include "service/arm.h"

#include <Arduino.h>

#include "service/servo_bus_wiring.h"

namespace {

constexpr uint32_t kControlPeriodMs = 10;

}  // namespace

Arm::Arm(DeviceConfig& config)
    : config_(config),
      bus_(servoSerial()),
      joints_{{bus_, config, "joint1"}, {bus_, config, "joint2"}, {bus_, config, "joint3"},
              {bus_, config, "joint4"}, {bus_, config, "joint5"}, {bus_, config, "joint6"}} {}

bool Arm::begin() {
  bus_.begin(kServoBaud, kServoRxPin, kServoTxPin);
  if (!config_.load()) return false;  // 이유는 DeviceConfig가 출력한다

  uint32_t count = 0;
  if (!config_.getUint("arm", "joints", count) || count < 1 || count > kMaxJoints) {
    Serial.printf("[arm] 설정 arm.joints: 1~%u 정수가 필요하다\n", unsigned(kMaxJoints));
    return false;
  }
  count_ = size_t(count);

  bool drivable = true;
  for (size_t i = 0; i < count_; ++i) drivable = joints_[i].begin() && drivable;  // 이유는 Joint가 출력한다
  distinctServoIds_ = checkServoIds();
  return drivable && distinctServoIds_;
}

// 서보가 같은 관절이 있으면 그렇다고 출력하고 false.
// 두 관절이 한 서보에 서로 다른 목표를 번갈아 쓰게 되므로, 이때는 토크를 켜지 않는다
bool Arm::checkServoIds() const {
  bool distinct = true;
  for (size_t i = 0; i < count_; ++i) {
    for (size_t j = i + 1; j < count_; ++j) {
      const Joint& a = joints_[i];
      const Joint& b = joints_[j];
      if (!a.started() || !b.started() || a.servoId() != b.servoId()) continue;
      Serial.printf("[arm] 설정 %s·%s의 servo_id가 같다 (%lu). 토크를 켜지 않는다\n", a.name(), b.name(),
                    (unsigned long)a.servoId());
      distinct = false;
    }
  }
  return distinct;
}

bool Arm::torqueOn() {
  if (torque_) return true;
  if (count_ == 0) {
    Serial.println("[arm] 토크를 켜지 않았다: 관절 설정이 없다");
    return false;
  }
  if (!distinctServoIds_) {
    Serial.println("[arm] 토크를 켜지 않았다: servo_id가 같은 관절이 있다");
    return false;
  }
  // 일부만 켰다가 다시 끄지 않도록, 켜기 전에 모든 관절을 구동할 수 있는지 본다
  bool drivable = true;
  for (size_t i = 0; i < count_; ++i) {
    if (joints_[i].calibrated()) continue;
    Serial.printf("[arm] 토크를 켜지 않았다: %s의 서보 설정이나 영점·한계가 없다\n", joints_[i].name());
    drivable = false;
  }
  if (!drivable) return false;

  for (size_t i = 0; i < count_; ++i) {
    if (joints_[i].torqueOn()) continue;  // 이유는 Joint가 출력한다
    Serial.println("[arm] 켜지 못한 관절이 있어 모든 관절의 토크를 끈다");
    torqueOff();
    return false;
  }
  torque_ = true;
  return true;
}

bool Arm::torqueOff() {
  if (count_ == 0) {
    Serial.println("[arm] 토크를 끄지 않았다: 관절 설정이 없다");
    return false;
  }
  torque_ = false;
  bool ok = true;
  for (size_t i = 0; i < count_; ++i) ok = joints_[i].torqueOff() && ok;  // 실패해도 나머지 관절은 끈다
  return ok;
}

bool Arm::setTarget(size_t index, float target, uint32_t durationMs, uint32_t nowMs) {
  if (index >= count_) {
    Serial.printf("[arm] 움직이지 않았다: %u번 관절이 없다 (관절 수 %u)\n", unsigned(index + 1), unsigned(count_));
    return false;
  }
  return joints_[index].setTarget(target, durationMs, nowMs);
}

void Arm::hold() {
  for (size_t i = 0; i < count_; ++i) joints_[i].hold();
}

void Arm::update(uint32_t nowMs) {
  if (nowMs - lastTickMs_ < kControlPeriodMs) return;
  lastTickMs_ = nowMs;
  for (size_t i = 0; i < count_; ++i) joints_[i].update(nowMs, kControlPeriodMs);
}

void Arm::printStatus() const {
  if (count_ == 0) return;
  for (size_t i = 0; i < count_; ++i) joints_[i].printStatus();
  Serial.print("[arm] bus");
  for (size_t i = 0; i < size_t(ServoResult::kCount); ++i) {
    const ServoResult r = ServoResult(i);
    Serial.printf(" %s=%lu", servoResultName(r), bus_.count(r));
  }
  Serial.println();
}
