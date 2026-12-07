#include "service/joint.h"

#include <Arduino.h>
#include <math.h>

#include "driver/sts_ids.h"

namespace {

// 서보 버스: Waveshare Bus Servo Adapter (A)의 UART 헤더(점퍼 A)에 같은 이름끼리 잇는다. TX→TXD, RX→RXD
constexpr int8_t kServoTxPin = 20;
constexpr int8_t kServoRxPin = 19;
constexpr uint32_t kServoBaud = 1000000;  // Feetech STS 계열 공장 기본값

constexpr uint32_t kControlPeriodMs = 10;
// 지령 위치가 바뀌는 최대 속도. 어떤 명령이 와도 이보다 빨리 움직이지 않는다 (임시값)
constexpr float kMaxSpeedRadPerS = 3.0f;
constexpr float kMaxStepRad = kMaxSpeedRadPerS * kControlPeriodMs / 1000.0f;

}  // namespace

Joint::Joint(DeviceConfig& config)
    : config_(config), bus_(Serial1), stsServo_(bus_, config), servo_(stsServo_) {}

bool Joint::begin() {
  bus_.begin(kServoBaud, kServoRxPin, kServoTxPin);
  if (!stsServo_.begin()) return false;  // 서보 설정이 틀리다. 이유는 StsServo가 출력한다

  radPerStep_ = 2.0f * float(M_PI) / float(servo_.stepsPerTurn());
  started_ = true;
  calibrated_ = loadCalibration();
  if (!calibrated_) Serial.println("[joint] 영점·한계가 없어 토크를 켜지 않는다. 손으로 돌려 raw 값을 보고 채운다");
  return calibrated_;
}

bool Joint::loadCalibration() {
  if (!config_.load()) return false;  // 이유는 DeviceConfig가 출력한다

  uint32_t zero = 0;
  uint32_t min = 0;
  uint32_t max = 0;
  const long lo = long(servo_.minPosition());
  const long hi = long(servo_.maxPosition());
  if (!config_.getUint("joint", "zero", zero) || !config_.getUint("joint", "min", min) ||
      !config_.getUint("joint", "max", max) || long(min) < lo || long(max) > hi || min >= max || zero < min ||
      zero > max) {
    Serial.printf("[joint] 설정 joint.zero·min·max: %ld~%ld 정수이고 min ≤ zero ≤ max, min < max여야 한다\n", lo, hi);
    return false;
  }
  zero_ = int32_t(zero);
  min_ = int32_t(min);
  max_ = int32_t(max);
  return true;
}

bool Joint::torqueOn() {
  if (!started_) {
    Serial.println("[joint] 토크를 켜지 않았다: 서보 설정이 없다");
    return false;
  }
  if (!calibrated_) {
    Serial.println("[joint] 토크를 켜지 않았다: 영점·한계가 없다");
    return false;
  }
  if (torque_) return true;

  if (!readState()) {
    Serial.println("[joint] 토크를 켜지 않았다: 서보 위치를 읽지 못했다");
    return false;
  }
  setpoint_ = state_.position;
  hold();

  // 서보에 남은 이전 목표로 튀지 않도록, 지금 위치를 목표로 쓴 것을 확인한 뒤 토크를 켠다
  const ServoResult goal = writeGoal();
  if (goal != ServoResult::kOk) {
    Serial.printf("[joint] 토크를 켜지 않았다: 목표 쓰기 실패 (%s)\n", servoResultName(goal));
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
    Serial.println("[joint] 토크를 끄지 않았다: 서보 설정이 없다");
    return false;
  }
  // 이미 꺼져 있다고 알고 있어도 보낸다. 재부팅 전에 켠 토크가 서보에 남아 있을 수 있다
  torque_ = false;
  return setTorque(false);
}

bool Joint::setTarget(float target, uint32_t durationMs, uint32_t nowMs) {
  if (!isfinite(target)) {
    Serial.println("[joint] 움직이지 않았다: 목표가 유한한 수가 아니다");
    return false;
  }
  if (!torque_) {
    Serial.println("[joint] 움직이지 않았다: 토크가 꺼져 있다");
    return false;
  }

  start_ = setpoint_;
  goal_ = constrain(target, toPosition(min_), toPosition(max_));
  startMs_ = nowMs;
  durationMs_ = durationMs;
  return true;
}

void Joint::hold() {
  start_ = goal_ = setpoint_;
  durationMs_ = 0;
}

void Joint::update(uint32_t nowMs) {
  if (!started_ || nowMs - lastTickMs_ < kControlPeriodMs) return;
  lastTickMs_ = nowMs;

  readState();
  if (!torque_) return;  // 토크가 꺼진 서보에 목표를 쓰지 않는다

  const uint32_t elapsed = nowMs - startMs_;
  const float progress = elapsed >= durationMs_ ? 1.0f : float(elapsed) / float(durationMs_);
  const float desired = start_ + (goal_ - start_) * progress;
  setpoint_ += constrain(desired - setpoint_, -kMaxStepRad, kMaxStepRad);
  writeGoal();  // 실패는 서보 쪽 통계에 남는다. 다음 주기에 다시 쓴다
}

// 응답이 없으면 마지막으로 읽은 값 대신 '-'
void Joint::printStatus() const {
  if (!started_) return;
  Serial.printf("[joint] torque=%s", torque_ ? "on" : "off");
  if (torque_) Serial.printf(" set=%.3f", setpoint_);
  if (state_.valid) {
    const ServoState& servo = state_.servo;
    Serial.printf(" raw=%ld", long(servo.position));
    if (calibrated_) Serial.printf(" rad=%.3f", state_.position);
    Serial.printf(" load=%.2f temp=%d volt=%.1f status=0x%02x", servo.load, servo.temperatureC, servo.voltage,
                  unsigned(servo.status));
  } else {
    Serial.print(" -");
  }
  Serial.printf(" | servo id=%u", stsServo_.id());
  for (size_t i = 0; i < size_t(ServoResult::kCount); ++i) {
    const ServoResult r = ServoResult(i);
    Serial.printf(" %s=%lu", servoResultName(r), bus_.count(r));
  }
  Serial.println();
}

bool Joint::scanServos() { return sts::scanIds(bus_) > 0; }

bool Joint::changeServoId(uint32_t from, uint32_t to) {
  // 관절 서보의 ID를 토크가 켜진 채로 바꾸면 그 뒤로 지령이 닿지 않는다
  if (torque_) {
    Serial.println("[joint] ID를 바꾸지 않았다: 토크를 먼저 끈다 (off)");
    return false;
  }
  if (!sts::changeId(bus_, from, to)) return false;  // 이유는 sts::changeId가 출력한다
  if (started_ && from == stsServo_.id()) {
    Serial.printf("[joint] 관절 서보(servo.id=%u)의 ID가 바뀌었다 (새 ID %lu). 이 서보를 계속 쓰려면 설정 servo.id를 "
                  "고쳐 올리고(uploadfs) 재부팅한다\n",
                  unsigned(stsServo_.id()), (unsigned long)to);
  }
  return true;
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
  Serial.printf("[joint] 토크 %s 실패 (%s)\n", enable ? "켜기" : "끄기", servoResultName(result));
  return false;
}

// 지령 위치를 서보 목표로 쓴다
ServoResult Joint::writeGoal() {
  const long steps = long(zero_) + lroundf(setpoint_ / radPerStep_);
  return servo_.writeGoal(int32_t(constrain(steps, long(servo_.minPosition()), long(servo_.maxPosition()))));
}

// 서보 위치 [스텝] → 관절 각도 [rad]
float Joint::toPosition(int32_t steps) const { return float(steps - zero_) * radPerStep_; }
