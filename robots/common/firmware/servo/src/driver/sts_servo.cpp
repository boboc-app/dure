#include "driver/sts_servo.h"

#include <Arduino.h>

#include "driver/sts_registers.h"

namespace {

// 한 번에 읽는 상태 구간: 현재 위치부터 온도까지
constexpr uint8_t kStateAddress = sts::reg::kPresentPosition;
constexpr uint8_t kStateSize = sts::reg::kPresentTemperature - kStateAddress + 1;

}  // namespace

bool StsServo::begin() {
  configured_ = false;
  if (!config_.load()) return false;  // 이유는 DeviceConfig가 출력한다

  uint32_t id = 0;
  if (!config_.getUint(section_, "servo_id", id) || id > sts::kMaxId) {
    Serial.printf("[servo] 설정 %s.servo_id: 0~%u 정수가 필요하다\n", section_, sts::kMaxId);
    return false;
  }
  id_ = uint8_t(id);
  configured_ = true;

  uint8_t model[2];
  const ServoReply reply = bus_.read(id_, sts::reg::kModelNumber, model, sizeof(model));
  if (reply.result != ServoResult::kOk) {
    Serial.printf("[servo] STS id=%u: 응답 없음 (%s). 배선·전원·ID를 확인한다\n", id_,
                  servoResultName(reply.result));
    return true;
  }
  uint8_t torque = 0;
  const bool torqueRead = bus_.read(id_, sts::reg::kTorqueEnable, &torque, 1).result == ServoResult::kOk;
  Serial.printf("[servo] STS id=%u: 모델 번호 %u, 토크 %s\n", id_, sts::readU16(model),
                !torqueRead ? "?" : torque != 0 ? "켜짐" : "꺼짐");
  return true;
}

ServoResult StsServo::readState(ServoState& out) {
  if (!configured_) return ServoResult::kBadRequest;
  uint8_t data[kStateSize];
  const ServoReply reply = bus_.read(id_, kStateAddress, data, kStateSize);
  if (reply.result != ServoResult::kOk) return reply.result;

  out.position = sts::decodeSignMagnitude(sts::readU16(data + sts::reg::kPresentPosition - kStateAddress), 15);
  out.load = sts::decodeSignMagnitude(sts::readU16(data + sts::reg::kPresentLoad - kStateAddress), 10) / 1000.0f;
  out.voltage = data[sts::reg::kPresentVoltage - kStateAddress] / 10.0f;
  out.temperatureC = data[sts::reg::kPresentTemperature - kStateAddress];
  out.status = reply.status;
  return ServoResult::kOk;
}

ServoResult StsServo::setTorque(bool enable) {
  if (!configured_) return ServoResult::kBadRequest;
  const uint8_t value = enable ? 1 : 0;
  return bus_.write(id_, sts::reg::kTorqueEnable, &value, 1).result;
}

ServoResult StsServo::writeGoal(int32_t position) {
  if (!configured_ || position < minPosition() || position > maxPosition()) return ServoResult::kBadRequest;
  uint8_t goal[2];
  sts::writeU16(goal, uint16_t(position));
  return bus_.write(id_, sts::reg::kGoalPosition, goal, sizeof(goal)).result;
}
