#pragma once

// 로봇팔. 관절(Joint) 여러 개와, 관절들이 나눠 쓰는 서보 버스를 갖는다. main은 Arm만 안다.
//
// - 서보 버스는 UART1 하나다 (배선은 servo_bus_wiring.h). Arm이 열고 관절들에 넘긴다
// - 설정 파일 [arm]의 joints가 관절 수(1~kMaxJoints)이고, n번째 관절의 설정은 [joint<n>]에 있다 (n은 1부터)
// - 토크는 모든 관절을 함께 켜고 끈다. 구동할 수 없는 관절이 하나라도 있으면 켜지 않는다
// - 목표는 관절마다 따로 준다. 보간·클램프·속도 제한은 관절이 한다 (joint.h)
// - 제어 주기마다 관절을 차례로 돌린다. 관절마다 서보 상태를 읽고, 토크가 켜져 있으면 목표를 쓴다
// 명령이 실패하면 이유를 시리얼로 출력하고 false를 돌려준다.
// 함수의 index는 0부터 센 관절 순서다 (index 0이 [joint1]).

#include <stddef.h>
#include <stdint.h>

#include "device_config.h"
#include "io/sts_bus.h"
#include "service/joint.h"

class Arm {
 public:
  static constexpr size_t kMaxJoints = 6;  // SO-101의 관절 수

  explicit Arm(DeviceConfig& config);

  Arm(const Arm&) = delete;
  Arm& operator=(const Arm&) = delete;

  // 서보 버스를 열고, 설정의 관절 수만큼 관절을 시작한다 (관절마다 서보 확인, 영점·한계 읽기).
  // 관절 수 설정이 없거나 틀리면 관절을 하나도 시작하지 않는다.
  // 구동할 수 없는 관절이 있어도 나머지 관절의 상태는 읽는다. 모든 관절을 구동할 수 있으면 true
  bool begin();

  // 모든 관절의 토크를 켠다 (관절마다 지금 위치를 목표로 쓴 뒤). 이미 켜져 있으면 아무것도 하지 않는다.
  // 구동할 수 없는 관절이 있으면 아무것도 켜지 않는다. 켜는 도중 실패하면 모든 관절을 끈다
  bool torqueOn();
  // 모든 관절의 토크를 끈다. 끄지 못한 관절이 있으면 false지만, 어느 쪽이든 지령 위치는 더 쓰지 않는다
  bool torqueOff();
  // 관절 하나를 목표 각도 [rad]로 durationMs 동안 보간한다. 그 관절의 진행 중인 보간은 대체한다
  bool setTarget(size_t index, float target, uint32_t durationMs, uint32_t nowMs);
  // 모든 관절을 지금 지령 위치에서 멈춘다
  void hold();

  // loop에서 계속 부른다. 제어 주기마다 관절들의 상태를 읽고, 토크가 켜져 있으면 지령 위치를 쓴다
  void update(uint32_t nowMs);

  // 관절마다 한 줄씩 상태를 출력하고, 서보 버스의 통신 결과별 누적 수를 한 줄로 출력한다.
  // 관절 설정이 없으면 출력하지 않는다
  void printStatus() const;

  size_t jointCount() const { return count_; }
  bool torqueEnabled() const { return torque_; }
  // 아래 둘은 index < jointCount()일 때만 부른다
  const JointState& state(size_t index) const { return joints_[index].state(); }
  float setpoint(size_t index) const { return joints_[index].setpoint(); }  // 지령 위치 [rad]

 private:
  bool checkServoIds() const;

  DeviceConfig& config_;

  // 관절들이 나눠 쓰는 서보 버스. 서보 종류를 바꿀 때 Joint의 서보 멤버와 함께 바꾼다
  StsBus bus_;
  // 이름이 설정 파일의 섹션 이름이다 (joint1~joint6). 앞에서부터 count_개만 쓴다
  Joint joints_[kMaxJoints];
  size_t count_ = 0;

  bool distinctServoIds_ = false;
  bool torque_ = false;
  uint32_t lastTickMs_ = 0;
};
