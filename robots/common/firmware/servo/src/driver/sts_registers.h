#pragma once

// Feetech STS 계열 메모리 표 중 쓰는 것만. STS3215, Waveshare ST3215 등이 같은 표를 쓴다.
// 주소 0~39는 EEPROM이고 40부터는 RAM이다. EEPROM에 쓴 값은 잠금(kLock)을 풀었을 때만 전원을 꺼도 남는다.
//
// 응답의 상태 비트 (FrameParser::status):
//   bit0 전압, bit1 각도 센서, bit2 과열, bit3 과전류, bit5 과부하

#include <stdint.h>

namespace sts::reg {

// 2바이트, 읽기 전용. Feetech SDK·LeRobot은 모델 번호로 읽고(STS3215 = 777),
// Waveshare 문서는 서보 버전 주·부(1바이트씩)로 적는다
constexpr uint8_t kModelNumber = 3;
constexpr uint8_t kId = 5;                   // 1바이트, EEPROM: 0~253. 출하 때 1
constexpr uint8_t kTorqueEnable = 40;        // 1바이트: 0 끔, 1 켬
constexpr uint8_t kGoalPosition = 42;        // 2바이트 [스텝], 부호 비트 15
// 1바이트: 0이면 EEPROM에 쓴 값이 전원을 꺼도 남고, 1이면 남지 않는다. RAM이라 전원을 켜면 1이다
constexpr uint8_t kLock = 55;
constexpr uint8_t kPresentPosition = 56;     // 2바이트 [스텝], 부호 비트 15
constexpr uint8_t kPresentLoad = 60;         // 2바이트 [0.1%], 부호 비트 10
constexpr uint8_t kPresentVoltage = 62;      // 1바이트 [0.1V]
constexpr uint8_t kPresentTemperature = 63;  // 1바이트 [°C]

}  // namespace sts::reg
