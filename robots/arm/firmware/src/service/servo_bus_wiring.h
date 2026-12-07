#pragma once

// 로봇팔 노드의 서보 버스 배선. 버스를 여는 팔(Arm)과 서보 ID 설정(ServoSetup)이 같이 쓴다.
// Waveshare Bus Servo Adapter (A)의 UART 헤더(점퍼 A)에 같은 이름끼리 잇는다. TX→TXD, RX→RXD

#include <HardwareSerial.h>
#include <stdint.h>

constexpr int8_t kServoTxPin = 20;
constexpr int8_t kServoRxPin = 19;
constexpr uint32_t kServoBaud = 1000000;  // Feetech STS 계열 공장 기본값

inline HardwareSerial& servoSerial() { return Serial1; }  // UART1
