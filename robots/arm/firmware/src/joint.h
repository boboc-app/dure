#pragma once

// 관절 하나를 STS3215 서보 하나로 구동한다. 팔 전체로 넓히기 전에 서보 1개로 구동을 확인하는 단계다.
//
// - 설정 파일 [joint]의 서보 ID, 영점, 한계(서보 위치)를 쓴다
// - 관절 각도 [rad] = (서보 위치 - 영점) × 2π / 4096
// - 목표가 오면 지금 지령 위치에서 목표까지 duration_ms 동안 선형 보간한다 (MoveTo·StreamSetpoint 공통)
// - 어떤 목표든 한계로 클램프하고, 지령 위치가 바뀌는 속도를 제한한다
// - 토크는 명령으로만 켜고 끈다. 부팅 때는 서보의 토크 상태를 건드리지 않는다

#include "device_config.h"
#include "node.pb.h"
#include "sts_bus.h"

using AckResult = dure_node_v1_AckResult;

// 서보에서 읽은 상태
struct ServoState {
  bool valid = false;        // 마지막 읽기에서 응답을 받았나. false면 나머지는 그 전에 읽은 값
  int16_t raw = 0;           // 서보 위치 [스텝]
  float position = 0;        // 관절 각도 [rad]. 영점이 없으면 0
  float load = 0;            // 부하 비율 (-1.0 ~ 1.0)
  uint8_t voltageDv = 0;     // [0.1V]
  uint8_t temperatureC = 0;  // [°C]
  uint8_t status = 0;        // 서보 상태 비트 (sts_registers.h)
};

class Joint {
 public:
  Joint(StsBus& bus, DeviceConfig& config) : bus_(bus), config_(config) {}

  Joint(const Joint&) = delete;
  Joint& operator=(const Joint&) = delete;

  // 설정을 읽고 서보의 모델과 토크 상태를 출력한다. 버스는 미리 begin해 둔다.
  // ID가 없거나 틀리면 서보를 쓰지 않는다. 영점·한계가 없거나 틀리면 상태만 읽고 토크를 켜지 않는다.
  // 구동할 수 있으면 true
  bool begin();

  // 지금 위치를 목표로 쓴 뒤 토크를 켠다. 이미 켜져 있으면 아무것도 하지 않는다
  AckResult torqueOn();
  // 토크를 끈다. 서보가 응답하지 않으면 REJECTED지만, 어느 쪽이든 지령 위치는 더 쓰지 않는다
  AckResult torqueOff();
  // 목표 [rad]로 보간을 시작한다 (targets는 1개). 진행 중인 보간은 대체한다
  AckResult setTarget(const float* targets, size_t count, uint32_t durationMs, uint32_t nowMs);
  // 지금 지령 위치에서 멈춘다
  void hold();

  // loop에서 계속 부른다. 제어 주기마다 상태를 읽고, 토크가 켜져 있으면 지령 위치를 쓴다
  void update(uint32_t nowMs);

  bool hasServo() const { return hasServo_; }
  bool calibrated() const { return calibrated_; }
  bool torqueEnabled() const { return torque_; }
  uint8_t id() const { return id_; }
  const ServoState& state() const { return state_; }
  float setpoint() const { return setpoint_; }  // 지령 위치 [rad]

 private:
  bool loadConfig();
  bool readState();
  bool writeTorque(uint8_t enable);
  BusResult writeGoal();
  float minPosition() const;
  float maxPosition() const;

  StsBus& bus_;
  DeviceConfig& config_;
  bool hasServo_ = false;
  bool calibrated_ = false;
  bool torque_ = false;
  uint8_t id_ = 0;
  uint16_t zero_ = 0;  // 0 rad인 서보 위치
  uint16_t min_ = 0;
  uint16_t max_ = 0;
  ServoState state_;

  // 보간: start_ → goal_ (durationMs_ 동안). setpoint_는 속도 제한을 거친 지령 위치
  float start_ = 0;
  float goal_ = 0;
  float setpoint_ = 0;
  uint32_t startMs_ = 0;
  uint32_t durationMs_ = 0;
  uint32_t lastTickMs_ = 0;
};
