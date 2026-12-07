#include "service/arm.h"

#include <Arduino.h>

#include "service/servo_bus_wiring.h"

namespace {

constexpr uint32_t kControlPeriodMs = 10;
// 관절 수의 상한. 관절마다 서보 ID가 달라야 하므로, 한 버스에서 구별되는 서보 수(ID 0~253)를 넘을 수 없다
constexpr uint32_t kMaxJoints = sts::kMaxId + 1;

}  // namespace

Arm::Arm(DeviceConfig& config) : config_(config), bus_(servoSerial()) {}

bool Arm::begin() {
  bus_.begin(kServoBaud, kServoRxPin, kServoTxPin);
  if (!config_.load()) return false;  // 이유는 DeviceConfig가 출력한다

  uint32_t count = 0;
  if (!config_.getUint("arm", "joints", count) || count < 1 || count > kMaxJoints) {
    Serial.printf("[arm] 설정 arm.joints: 1~%lu 정수가 필요하다\n", (unsigned long)kMaxJoints);
    return false;
  }

  joints_.reserve(count);
  bool drivable = true;
  for (uint32_t number = 1; number <= count; ++number) {
    joints_.push_back(std::unique_ptr<Joint>(new Joint(bus_, config_, number)));
    drivable = joints_.back()->begin() && drivable;  // 이유는 Joint가 출력한다
  }
  distinctServoIds_ = checkServoIds();
  return drivable && distinctServoIds_;
}

// 서보가 같은 관절이 있으면 그렇다고 출력하고 false.
// 두 관절이 한 서보에 서로 다른 목표를 번갈아 쓰게 되므로, 이때는 토크를 켜지 않는다
bool Arm::checkServoIds() const {
  bool distinct = true;
  for (size_t i = 0; i < joints_.size(); ++i) {
    for (size_t j = i + 1; j < joints_.size(); ++j) {
      const Joint& a = *joints_[i];
      const Joint& b = *joints_[j];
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
  if (joints_.empty()) {
    Serial.println("[arm] 토크를 켜지 않았다: 관절 설정이 없다");
    return false;
  }
  if (!distinctServoIds_) {
    Serial.println("[arm] 토크를 켜지 않았다: servo_id가 같은 관절이 있다");
    return false;
  }
  // 일부만 켰다가 다시 끄지 않도록, 켜기 전에 모든 관절을 구동할 수 있는지 본다
  bool drivable = true;
  for (const auto& joint : joints_) {
    if (joint->calibrated()) continue;
    Serial.printf("[arm] 토크를 켜지 않았다: %s의 서보 설정이나 영점·한계가 없다\n", joint->name());
    drivable = false;
  }
  if (!drivable) return false;

  for (const auto& joint : joints_) {
    if (joint->torqueOn()) continue;  // 이유는 Joint가 출력한다
    Serial.println("[arm] 켜지 못한 관절이 있어 모든 관절의 토크를 끈다");
    torqueOff();
    return false;
  }
  torque_ = true;
  return true;
}

bool Arm::torqueOff() {
  if (joints_.empty()) {
    Serial.println("[arm] 토크를 끄지 않았다: 관절 설정이 없다");
    return false;
  }
  torque_ = false;
  bool ok = true;
  for (const auto& joint : joints_) ok = joint->torqueOff() && ok;  // 실패해도 나머지 관절은 끈다
  return ok;
}

bool Arm::setTarget(uint32_t servoId, float targetRadian, uint32_t durationMs, uint32_t nowMs) {
  Joint* joint = find(servoId);
  if (joint == nullptr) {
    Serial.printf("[arm] 움직이지 않았다: 서보 ID가 %lu인 관절이 없다\n", (unsigned long)servoId);
    return false;
  }
  return joint->setTarget(targetRadian, durationMs, nowMs);
}

void Arm::hold() {
  for (const auto& joint : joints_) joint->hold();
}

void Arm::update(uint32_t nowMs) {
  if (nowMs - lastTickMs_ < kControlPeriodMs) return;
  lastTickMs_ = nowMs;
  for (const auto& joint : joints_) joint->update(nowMs, kControlPeriodMs);
}

const JointState* Arm::state(uint32_t servoId) const {
  const Joint* joint = find(servoId);
  return joint != nullptr ? &joint->state() : nullptr;
}

float Arm::setpoint(uint32_t servoId) const {
  const Joint* joint = find(servoId);
  return joint != nullptr ? joint->setpoint() : 0.0f;
}

// 서보 ID가 servoId인 관절. 없으면 nullptr. 서보 설정이 틀려 시작하지 못한 관절은 ID가 없으므로 찾지 않는다
Joint* Arm::find(uint32_t servoId) const {
  for (const auto& joint : joints_) {
    if (joint->started() && joint->servoId() == servoId) return joint.get();
  }
  return nullptr;
}

void Arm::printStatus() const {
  if (joints_.empty()) return;
  for (const auto& joint : joints_) joint->printStatus();
  Serial.print("[arm] bus");
  for (size_t i = 0; i < size_t(ServoResult::kCount); ++i) {
    const ServoResult r = ServoResult(i);
    Serial.printf(" %s=%lu", servoResultName(r), bus_.count(r));
  }
  Serial.println();
}
