#pragma once

// 서보 ID 설정 펌웨어(env servo-setup)의 서비스. 버스에 물린 서보의 ID를 찾고 바꾼다.
// 이 펌웨어에서는 버스를 쓰는 객체가 이것뿐이라 버스를 직접 갖는다 (배선은 servo_bus_wiring.h).
// 찾기·바꾸기 절차는 공통 servo 라이브러리의 driver/sts_ids에 있고, 결과와 실패 이유는 그쪽이 출력한다.

#include <stdint.h>

#include "io/sts_bus.h"

class ServoSetup {
 public:
  ServoSetup();

  ServoSetup(const ServoSetup&) = delete;
  ServoSetup& operator=(const ServoSetup&) = delete;

  // 서보 버스를 연다
  void begin();

  // 버스에 물린 서보를 모두 찾아 ID, 모델 번호, 위치를 출력한다. 하나라도 응답하면 true
  bool scan();
  // 서보의 ID를 from에서 to로 바꾼다 (서보 EEPROM에 남는다). 새 ID로 읽어 확인하면 true
  bool changeId(uint32_t from, uint32_t to);

 private:
  StsBus bus_;
};
