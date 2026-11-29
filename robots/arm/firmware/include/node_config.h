#pragma once
// 노드 공통 설정. 임시값은 protocol/node-udp/README.md "스켈레톤에서 임시로 정한 것" 참고.

#include <cstdint>

// 로봇마다 다르게: platformio.ini 의 build_flags 에 -DDURE_ROBOT_ID=2 처럼 준다 (이후 NVS로)
#ifndef DURE_ROBOT_ID
#define DURE_ROBOT_ID 1
#endif

constexpr uint32_t kRobotId = DURE_ROBOT_ID;
constexpr uint16_t kUdpPort = 47100;
constexpr uint32_t kCommandTimeoutMs = 300;
constexpr uint32_t kControlPeriodUs = 20000;  // 50 Hz: 서보 읽기·쓰기 + State 송신
constexpr int kMaxPacketsPerLoop = 16;        // 한 번에 처리할 최대 수신 패킷 수

// State.servo_errors: 하위 8비트는 STS 상태 패킷 에러 비트, 그 위는 노드가 정한 비트
constexpr uint32_t kServoErrNoResponse = 1u << 8;
