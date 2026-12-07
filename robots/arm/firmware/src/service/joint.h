#pragma once

// 관절 하나를 서보 하나로 구동한다. 팔 전체로 넓히기 전에 서보 1개로 구동을 확인하는 단계다.
// 서보 버스와 서보는 Joint가 갖고, 서보와의 통신은 Joint만 한다 (main은 Joint만 안다).
// 버스를 가진 쪽이라 버스에 물린 서보의 ID를 찾고 바꾸는 일(조립 전 ID 설정)도 맡는다.
//
// - 서보는 Feetech STS 계열(StsServo)이고 UART1 버스에 물린다 (배선은 joint.cpp)
// - 설정 파일 [servo]의 ID, [joint]의 영점·한계(서보 위치 [스텝])를 쓴다
// - 관절 각도 [rad] = (서보 위치 - 영점) × 2π / 서보의 한 바퀴 스텝 수
// - 목표가 오면 지금 지령 위치에서 목표까지 정해진 시간 동안 선형 보간한다
// - 어떤 목표든 한계로 클램프하고, 지령 위치가 바뀌는 속도를 제한한다
// - 토크는 명령으로만 켜고 끈다. 부팅 때는 서보의 토크 상태를 건드리지 않는다
// 명령이 실패하면 이유를 시리얼로 출력하고 false를 돌려준다.

#include "device_config.h"
#include "driver/position_servo.h"
#include "driver/sts_servo.h"
#include "io/sts_bus.h"

struct JointState {
  bool valid = false;  // 마지막 읽기에서 응답을 받았나. false면 servo는 그 전에 읽은 값
  ServoState servo;    // 서보 고유 단위
  float position = 0;  // 관절 각도 [rad]. 영점이 없으면 0
};

class Joint {
 public:
  explicit Joint(DeviceConfig& config);

  Joint(const Joint&) = delete;
  Joint& operator=(const Joint&) = delete;

  // 서보 버스를 열고 서보를 확인한 뒤(모델 번호·토크 상태 출력), 영점·한계를 읽는다.
  // 서보 설정이 틀리면 시작하지 않는다. 영점·한계가 없거나 틀리면 상태만 읽고 토크를 켜지 않는다.
  // 구동할 수 있으면 true
  bool begin();

  // 지금 위치를 목표로 쓴 뒤 토크를 켠다. 이미 켜져 있으면 아무것도 하지 않는다
  bool torqueOn();
  // 토크를 끈다. 서보가 응답하지 않으면 false지만, 어느 쪽이든 지령 위치는 더 쓰지 않는다
  bool torqueOff();
  // 목표 각도 [rad]로 durationMs 동안 보간한다. 진행 중인 보간은 대체한다
  bool setTarget(float target, uint32_t durationMs, uint32_t nowMs);
  // 지금 지령 위치에서 멈춘다
  void hold();

  // loop에서 계속 부른다. 제어 주기마다 상태를 읽고, 토크가 켜져 있으면 지령 위치를 쓴다
  void update(uint32_t nowMs);

  // 관절·서보 상태와 서보 통신 결과별 누적 수를 한 줄로 출력한다. 시작하지 않았으면 출력하지 않는다
  void printStatus() const;

  // 버스에 물린 서보를 모두 찾아 ID, 모델 번호, 위치를 출력한다. 서보 설정이 없어도 된다. 하나라도 찾으면 true
  bool scanServos();
  // 버스에 물린 서보의 ID를 from에서 to로 바꾼다 (서보 EEPROM에 남는다). 서보 설정이 없어도 되지만,
  // 토크가 켜져 있으면 바꾸지 않는다. 관절 서보의 ID를 바꿨으면 설정을 고쳐야 한다고 출력한다
  bool changeServoId(uint32_t from, uint32_t to);

  bool started() const { return started_; }
  bool calibrated() const { return calibrated_; }
  bool torqueEnabled() const { return torque_; }
  const JointState& state() const { return state_; }
  float setpoint() const { return setpoint_; }  // 지령 위치 [rad]

 private:
  bool loadCalibration();
  bool readState();
  bool setTorque(bool enable);
  ServoResult writeGoal();
  float toPosition(int32_t steps) const;

  DeviceConfig& config_;

  // 서보. 종류를 바꿀 때 고칠 곳은 이 멤버들과, 이들을 직접 쓰는 생성자·begin·printStatus·scanServos·
  // changeServoId뿐이다.
  // 제어 코드는 servo_(PositionServo 인터페이스)로만 서보를 다룬다
  StsBus bus_;
  StsServo stsServo_;
  PositionServo& servo_;

  bool started_ = false;
  bool calibrated_ = false;
  bool torque_ = false;
  int32_t zero_ = 0;  // 0 rad인 서보 위치 [스텝]
  int32_t min_ = 0;
  int32_t max_ = 0;
  float radPerStep_ = 0;
  JointState state_;

  // 보간: start_ → goal_ (durationMs_ 동안). setpoint_는 속도 제한을 거친 지령 위치
  float start_ = 0;
  float goal_ = 0;
  float setpoint_ = 0;
  uint32_t startMs_ = 0;
  uint32_t durationMs_ = 0;
  uint32_t lastTickMs_ = 0;
};
