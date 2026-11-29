#pragma once
// SO-101 기반 로봇팔 설정
//
// 관절 표는 robots/arm/config/arm.yaml 과 같은 값이다. 함께 고친다.
// 관절 한계·속도와 캘리브레이션은 임시값이다.

#include <cstddef>
#include <cstdint>

#include "node_core.h"

namespace arm {

//                                  name            id   min[rad]  max[rad]  max_vel[rad/s]
constexpr dure::JointSpec kJoints[] = {
    {"shoulder_pan", 1, -1.90f, 1.90f, 2.0f},
    {"shoulder_lift", 2, -1.75f, 1.75f, 2.0f},
    {"elbow_flex", 3, -1.70f, 1.70f, 2.0f},
    {"wrist_flex", 4, -1.65f, 1.65f, 2.0f},
    {"wrist_roll", 5, -2.80f, 2.80f, 3.0f},
    {"gripper", 6, 0.00f, 1.70f, 3.0f},
};
constexpr size_t kJointCount = sizeof(kJoints) / sizeof(kJoints[0]);
static_assert(kJointCount <= dure::kMaxJoints, "node.options max_count 초과");

// 개별 로봇 캘리브레이션 (임시): raw = zero_raw + direction * rad * 4096 / 2π
// 저장 위치 미정 (NVS 후보). 지금은 모든 관절이 중앙(2048) = 0 rad.
constexpr int16_t kZeroRaw[kJointCount] = {2048, 2048, 2048, 2048, 2048, 2048};
constexpr int8_t kDirection[kJointCount] = {1, 1, 1, 1, 1, 1};

// 서보 버스: ESP32-S3 UART1 → 서보 어댑터 보드 → STS3215 (1 Mbps)
// N16R8은 GPIO35~37을 옥탈 PSRAM이 쓰므로 피한다.
constexpr int kServoTxPin = 17;
constexpr int kServoRxPin = 18;
constexpr uint32_t kServoBaud = 1000000;

}  // namespace arm
