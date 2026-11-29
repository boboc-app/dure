// Dure 로봇팔 노드 (ESP32-S3)
//
// 하는 일: UDP로 받은 관절 명령 실행, 서보 상태 수집·보고, 안전 정지
// 동작 규칙은 NodeCore(node_core.*)에 있고, 여기서는 Wi-Fi·UDP·서보 버스만 다룬다.

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_timer.h>

#include <cmath>

#include "arm_config.h"
#include "dure/node_protocol.h"
#include "dure/sts_bus.h"
#include "node_config.h"
#include "node_core.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "include/secrets.example.h 를 include/secrets.h 로 복사해 Wi-Fi 정보를 채우세요"
#endif

namespace {

constexpr float kRadPerRaw = 2.0f * static_cast<float>(M_PI) / dure::sts::kPositionsPerRev;

HardwareSerial& servo_serial = Serial1;
dure::ArduinoByteStream servo_stream(servo_serial);
dure::StsBus bus(servo_stream);
WiFiUDP udp;
dure::NodeCore core(kRobotId, arm::kJoints, arm::kJointCount, kCommandTimeoutMs);

bool udp_started = false;
bool has_peer = false;
IPAddress peer_ip;
uint16_t peer_port = 0;

uint8_t rx_buf[dure::kMaxDatagramSize + 1];
uint8_t tx_buf[dure::kMaxDatagramSize];

uint8_t servo_ids[arm::kJointCount];
dure::ServoFeedback feedback[arm::kJointCount];
bool feedback_ok[arm::kJointCount];
bool torque_applied = false;
uint64_t next_control_us = 0;

uint64_t nowUs() { return static_cast<uint64_t>(esp_timer_get_time()); }

float rawToRad(size_t i, int16_t raw) {
  return arm::kDirection[i] * (raw - arm::kZeroRaw[i]) * kRadPerRaw;
}

uint16_t radToRaw(size_t i, float rad) {
  const long raw = lroundf(arm::kZeroRaw[i] + arm::kDirection[i] * rad / kRadPerRaw);
  return static_cast<uint16_t>(constrain(raw, 0L, static_cast<long>(dure::sts::kPositionsPerRev - 1)));
}

void sendEnvelope(const dure_node_v1_Envelope& env) {
  if (!has_peer) return;
  const size_t n = dure::encodePacket(env, tx_buf, sizeof(tx_buf));
  if (n == 0) return;
  udp.beginPacket(peer_ip, peer_port);
  udp.write(tx_buf, n);
  udp.endPacket();
}

void receivePackets() {
  for (int i = 0; i < kMaxPacketsPerLoop; ++i) {
    const int size = udp.parsePacket();
    if (size <= 0) return;
    const int len = udp.read(rx_buf, sizeof(rx_buf));
    if (len <= 0 || size > static_cast<int>(dure::kMaxDatagramSize)) continue;

    dure_node_v1_Envelope env;
    if (dure::decodePacket(rx_buf, static_cast<size_t>(len), &env) != dure::DecodeResult::kOk) continue;
    if (!core.accepts(env)) continue;

    // 응답은 마지막으로 유효한 패킷을 보낸 주소로. 피어가 바뀌면 링크 추적을 초기화 (임시 규칙)
    const IPAddress ip = udp.remoteIP();
    const uint16_t port = udp.remotePort();
    if (!has_peer || ip != peer_ip || port != peer_port) {
      core.resetLink();
      peer_ip = ip;
      peer_port = port;
      has_peer = true;
      Serial.printf("[node] peer %s:%u\n", ip.toString().c_str(), port);
    }

    dure_node_v1_Envelope reply;
    if (core.handle(env, nowUs(), &reply)) sendEnvelope(reply);
  }
}

void readServos() {
  float positions[dure::kMaxJoints];
  for (size_t i = 0; i < arm::kJointCount; ++i) {
    feedback_ok[i] = bus.readFeedback(servo_ids[i], &feedback[i]);
    // 응답이 없으면 마지막 값을 유지한다
    positions[i] = feedback_ok[i] ? rawToRad(i, feedback[i].position) : core.measured()[i];
  }
  core.setMeasured(positions);
}

bool servoFaulted() {
  constexpr uint8_t kFaultBits = dure::sts::kErrOverload | dure::sts::kErrTemperature;
  for (size_t i = 0; i < arm::kJointCount; ++i) {
    if (feedback_ok[i] && (feedback[i].error & kFaultBits)) return true;
  }
  // TODO: 서보 무응답이 이어질 때의 처리 (지금은 servo_errors로 보고만 한다)
  return false;
}

void applyServos() {
  const bool want_torque = core.torqueEnabled();
  if (want_torque) {
    uint16_t raw[arm::kJointCount];
    for (size_t i = 0; i < arm::kJointCount; ++i) raw[i] = radToRaw(i, core.setpoint()[i]);
    // 토크를 켜기 전에 목표를 먼저 써서, 예전 목표 레지스터로 튀지 않게 한다
    bus.syncWriteGoalPositions(servo_ids, raw, arm::kJointCount);
  }
  if (want_torque != torque_applied) {
    for (size_t i = 0; i < arm::kJointCount; ++i) bus.setTorque(servo_ids[i], want_torque);
    torque_applied = want_torque;
  }
}

void sendState(uint64_t now_us) {
  dure_node_v1_Envelope env;
  core.makeState(now_us, &env);
  dure_node_v1_State& s = env.body.state;
  s.loads_count = s.temps_c_count = s.servo_errors_count = static_cast<pb_size_t>(arm::kJointCount);
  for (size_t i = 0; i < arm::kJointCount; ++i) {
    s.loads[i] = feedback_ok[i] ? feedback[i].load / 1000.0f : 0.0f;
    s.temps_c[i] = feedback[i].temperature_c;
    s.servo_errors[i] = feedback_ok[i] ? feedback[i].error : kServoErrNoResponse;
  }
  sendEnvelope(env);
}

void controlStep(uint64_t now_us) {
  readServos();
  if (servoFaulted() && core.safety() != dure_node_v1_SafetyState_SAFETY_STATE_FAULT) {
    core.fault(now_us);
    Serial.println("[node] servo fault");
  }
  core.tick(now_us);
  applyServos();
  sendState(now_us);
}

}  // namespace

void setup() {
  Serial.begin(115200);
  servo_serial.begin(arm::kServoBaud, SERIAL_8N1, arm::kServoRxPin, arm::kServoTxPin);

  for (size_t i = 0; i < arm::kJointCount; ++i) {
    servo_ids[i] = arm::kJoints[i].servo_id;
    // 부팅 직후는 IDLE: 토크를 끄고 움직이지 않는다
    if (!bus.setTorque(servo_ids[i], false)) {
      Serial.printf("[node] servo %u not responding\n", servo_ids[i]);
    }
  }
  readServos();

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // 지연 시간을 줄이기 위해 절전 끔
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("[node] robot_id=%lu, connecting to %s\n", static_cast<unsigned long>(kRobotId), WIFI_SSID);
}

void loop() {
  if (!udp_started && WiFi.status() == WL_CONNECTED) {
    udp.begin(kUdpPort);
    udp_started = true;
    Serial.printf("[node] listening on %s:%u\n", WiFi.localIP().toString().c_str(), kUdpPort);
  }
  if (udp_started) receivePackets();

  // Wi-Fi가 끊겨도 제어 주기는 계속 돈다. 명령이 끊기면 NodeCore가 TIMEOUT으로 정지시킨다
  const uint64_t now = nowUs();
  if (now >= next_control_us) {
    next_control_us = now + kControlPeriodUs;
    controlStep(now);
  }
}
