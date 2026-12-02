#pragma once

// Feetech STS 계열 서보 하나 (STS3215, Waveshare ST3215처럼 같은 메모리 표를 쓰는 모델).
// 한 바퀴가 4096스텝이고, 위치 모드에서 0~4095를 쓴다. 설정 파일 [servo]의 id를 쓴다.
// 모델 번호는 확인용으로 출력만 하고, 모델로 동작을 바꾸지 않는다.

#include "device_config.h"
#include "driver/position_servo.h"
#include "io/sts_bus.h"

class StsServo : public PositionServo {
 public:
  StsServo(StsBus& bus, DeviceConfig& config) : bus_(bus), config_(config) {}

  StsServo(const StsServo&) = delete;
  StsServo& operator=(const StsServo&) = delete;

  // 설정의 id를 읽고, 서보의 모델 번호와 토크 상태를 읽어 출력한다. 버스는 미리 begin해 둔다.
  // id가 없거나 틀리면 false이고, 이후 모든 명령은 kBadRequest.
  // 서보가 응답하지 않아도 true다 (나중에 연결해도 된다)
  bool begin();
  uint8_t id() const { return id_; }

  int32_t stepsPerTurn() const override { return 4096; }
  int32_t minPosition() const override { return 0; }
  int32_t maxPosition() const override { return 4095; }
  ServoResult readState(ServoState& out) override;
  ServoResult setTorque(bool enable) override;
  ServoResult writeGoal(int32_t position) override;

 private:
  StsBus& bus_;
  DeviceConfig& config_;
  bool configured_ = false;
  uint8_t id_ = 0;
};
