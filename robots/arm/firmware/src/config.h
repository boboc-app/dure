#pragma once

#include <stdint.h>

// 로봇마다 다른 값은 빌드 플래그로 덮어쓴다 (예: -DDURE_ROBOT_ID=2)
#ifndef DURE_ROBOT_ID
#define DURE_ROBOT_ID 1
#endif

namespace config {

// Envelope.robot_id가 이 값과 다른 패킷은 버린다
constexpr uint32_t kRobotId = DURE_ROBOT_ID;

// 노드 UDP 수신 포트. 임시값: protocol/node-udp에서 아직 정하지 않았다
constexpr uint16_t kUdpPort = 47000;

// WiFi가 끊긴 채로 이 시간이 지나면 직접 재접속을 시도한다
constexpr uint32_t kWifiRetryMs = 10000;

}  // namespace config
