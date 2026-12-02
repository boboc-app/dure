#pragma once

// 위치 제어 서보 하나의 인터페이스. 서보 종류(제조사·계열)마다 구현한다 (예: sts_servo.h).
// 관절처럼 서보를 쓰는 쪽은 이 인터페이스만 알고, 메모리 표·패킷 형식은 구현 안에 둔다.
//
// - 위치는 서보 고유 단위(스텝)로 주고받는다. 각도로 바꾸는 일은 쓰는 쪽이 stepsPerTurn()으로 한다
// - 서보와 통신하는 함수는 응답을 받거나 시간이 다 될 때까지 막는다
// 아두이노에 의존하지 않는다.

#include <stdint.h>

enum class ServoResult : uint8_t {
  kOk = 0,
  kTimeout,     // 응답 없음
  kCorrupt,     // 깨진 응답만 받음 (체크섬·길이 오류)
  kBadRequest,  // 인자가 틀려 보내지 않음 (설정 없음, 범위 밖 등)
  kCount,
};

inline const char* servoResultName(ServoResult result) {
  switch (result) {
    case ServoResult::kOk: return "ok";
    case ServoResult::kTimeout: return "timeout";
    case ServoResult::kCorrupt: return "corrupt";
    case ServoResult::kBadRequest: return "bad_request";
    default: return "?";
  }
}

// 서보에서 읽은 상태
struct ServoState {
  int32_t position = 0;      // [스텝]
  float load = 0;            // 최대 토크 대비 부하 (-1.0 ~ 1.0, 부호는 방향)
  float voltage = 0;         // [V]
  int16_t temperatureC = 0;  // [°C]
  uint32_t status = 0;       // 서보가 알려 준 오류·상태 비트 그대로. 뜻은 서보 종류마다 다르다
};

class PositionServo {
 public:
  virtual ~PositionServo() = default;

  virtual int32_t stepsPerTurn() const = 0;  // 한 바퀴 스텝 수
  virtual int32_t minPosition() const = 0;   // 목표로 쓸 수 있는 위치 범위 [스텝]
  virtual int32_t maxPosition() const = 0;

  // kOk가 아니면 out은 건드리지 않는다
  virtual ServoResult readState(ServoState& out) = 0;
  // 응답으로 적용을 확인한다
  virtual ServoResult setTorque(bool enable) = 0;
  // 목표 위치 [스텝]. 범위를 벗어나면 보내지 않고 kBadRequest
  virtual ServoResult writeGoal(int32_t position) = 0;
};
