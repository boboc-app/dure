#pragma once
// Feetech STS 시리즈(STS3215 등) 시리얼 버스 서보 드라이버
//
// 패킷: FF FF ID LEN INST PARAM... CHECKSUM
//   LEN = 파라미터 수 + 2, CHECKSUM = ~(ID + LEN + INST + PARAM...)
// STS 시리즈는 2바이트 값을 little-endian으로 쓴다 (SCS 시리즈는 big-endian).
//
// 레지스터 주소·에러 비트는 STS3215 메모리 표 기준이다. 실물로 확인한 뒤 이 주석을 지운다.

#include <cstddef>
#include <cstdint>

#include "dure/byte_stream.h"

namespace dure {
namespace sts {

constexpr uint8_t kBroadcastId = 0xFE;

constexpr uint8_t kInstPing = 0x01;
constexpr uint8_t kInstRead = 0x02;
constexpr uint8_t kInstWrite = 0x03;
constexpr uint8_t kInstSyncWrite = 0x83;

constexpr uint8_t kRegTorqueEnable = 40;
constexpr uint8_t kRegAcceleration = 41;
constexpr uint8_t kRegGoalPosition = 42;  // 2바이트
constexpr uint8_t kRegGoalTime = 44;      // 2바이트
constexpr uint8_t kRegGoalSpeed = 46;     // 2바이트, 0 = 최대 속도
constexpr uint8_t kRegLock = 55;
constexpr uint8_t kRegPresentPosition = 56;  // 2바이트
constexpr uint8_t kRegPresentSpeed = 58;     // 2바이트
constexpr uint8_t kRegPresentLoad = 60;      // 2바이트, bit10 = 방향, 0~1000 (0.1%)
constexpr uint8_t kRegPresentVoltage = 62;   // 0.1 V
constexpr uint8_t kRegPresentTemperature = 63;

// 상태 패킷 에러 비트
constexpr uint8_t kErrVoltage = 1u << 0;
constexpr uint8_t kErrSensor = 1u << 1;
constexpr uint8_t kErrTemperature = 1u << 2;
constexpr uint8_t kErrCurrent = 1u << 3;
constexpr uint8_t kErrAngle = 1u << 4;
constexpr uint8_t kErrOverload = 1u << 5;

constexpr uint16_t kPositionCenter = 2048;
constexpr uint16_t kPositionsPerRev = 4096;

constexpr size_t kMaxParams = 64;

uint8_t checksum(uint8_t id, uint8_t len, uint8_t inst, const uint8_t* params, size_t n);
// 부호 비트 표현(sign-magnitude) 해석
int16_t decodeSignMagnitude(uint16_t raw, uint8_t sign_bit);

}  // namespace sts

struct ServoFeedback {
  int16_t position = 0;      // raw 0~4095 (위치 모드)
  int16_t load = 0;          // -1000~1000 (0.1% 단위)
  uint8_t temperature_c = 0;
  uint8_t error = 0;         // 상태 패킷 에러 비트
};

class StsBus {
 public:
  // echo: 송신한 바이트가 수신선으로 되돌아오는 어댑터라면 true
  explicit StsBus(ByteStream& io, uint32_t timeout_us = 3000, bool echo = false)
      : io_(io), timeout_us_(timeout_us), echo_(echo) {}

  bool ping(uint8_t id);
  bool setTorque(uint8_t id, bool on);
  bool writeGoalPosition(uint8_t id, uint16_t raw);
  // 응답 없는 브로드캐스트. 여러 서보에 한 번에 목표 위치를 보낸다
  void syncWriteGoalPositions(const uint8_t* ids, const uint16_t* raw, size_t n);
  bool readFeedback(uint8_t id, ServoFeedback* out);

 private:
  bool write(uint8_t id, uint8_t addr, const uint8_t* data, size_t n);
  bool read(uint8_t id, uint8_t addr, uint8_t* data, size_t n, uint8_t* error);
  void sendPacket(uint8_t id, uint8_t inst, const uint8_t* params, size_t n);
  bool readStatus(uint8_t id, uint8_t* params, size_t n, uint8_t* error);

  ByteStream& io_;
  uint32_t timeout_us_;
  bool echo_;
};

}  // namespace dure
