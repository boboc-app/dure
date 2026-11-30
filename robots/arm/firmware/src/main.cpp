// 로봇팔 노드 펌웨어.
// 지금은 WiFi 접속과 노드 UDP 수신까지만 한다. 받은 패킷은 시리얼로 출력한다.

#include <Arduino.h>

#include "config.h"
#include "node_udp.h"
#include "wifi_link.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "src/secrets.h가 없다. src/secrets.example.h를 복사해 WiFi 정보를 채운다"
#endif

namespace {

constexpr uint32_t kStatsIntervalMs = 5000;

WifiLink wifi;
NodeUdp udp(wifi);  // UDP는 WiFi 위에서 동작한다
RxPacket packet;

void printTargets(const float* targets, pb_size_t count) {
  Serial.print('[');
  for (pb_size_t i = 0; i < count; ++i) Serial.printf(i == 0 ? "%.3f" : ", %.3f", targets[i]);
  Serial.print(']');
}

void printPacket(const RxPacket& p) {
  const Envelope& env = p.envelope;
  Serial.printf("[udp] %s:%u seq=%lu ", p.remoteIp.toString().c_str(), p.remotePort, env.seq);
  switch (env.which_body) {
    case dure_node_v1_Envelope_move_to_tag: {
      const auto& m = env.body.move_to;
      Serial.printf("MoveTo cmd_id=%lu duration_ms=%lu targets=", m.cmd_id, m.duration_ms);
      printTargets(m.targets, m.targets_count);
      break;
    }
    case dure_node_v1_Envelope_stream_setpoint_tag: {
      const auto& s = env.body.stream_setpoint;
      Serial.printf("StreamSetpoint duration_ms=%lu targets=", s.duration_ms);
      printTargets(s.targets, s.targets_count);
      break;
    }
    case dure_node_v1_Envelope_heartbeat_tag:
      Serial.print("Heartbeat");
      break;
    case dure_node_v1_Envelope_command_tag:
      Serial.printf("Command cmd_id=%lu kind=%d", env.body.command.cmd_id, env.body.command.kind);
      break;
    case dure_node_v1_Envelope_estop_tag:
      Serial.print("EStop");
      break;
  }
  Serial.println();
}

// 버려진 데이터그램을 확인할 수 있게, 결과별 누적 수가 바뀌었을 때만 출력한다
void printStatsIfChanged() {
  static uint32_t lastTotal = 0;
  uint32_t total = 0;
  for (size_t i = 0; i < size_t(DecodeResult::kCount); ++i) total += udp.count(DecodeResult(i));
  if (total == lastTotal) return;
  lastTotal = total;

  Serial.print("[udp] 누적");
  for (size_t i = 0; i < size_t(DecodeResult::kCount); ++i) {
    const DecodeResult r = DecodeResult(i);
    Serial.printf(" %s=%lu", decodeResultName(r), udp.count(r));
  }
  Serial.println();
}

}  // namespace

void setup() {
  Serial.begin(115200);
  Serial.printf("\n[node] robot_id=%lu UDP 포트=%u\n", config::kRobotId, config::kUdpPort);

  wifi.begin(secrets::kWifiSsid, secrets::kWifiPassword);
  if (!udp.begin(config::kUdpPort, config::kRobotId)) {
    Serial.println("[udp] 소켓을 열지 못했다");
  }
}

void loop() {
  wifi.update();
  while (udp.receive(packet)) printPacket(packet);

  static uint32_t lastStatsMs = 0;
  const uint32_t now = millis();
  if (now - lastStatsMs >= kStatsIntervalMs) {
    lastStatsMs = now;
    printStatsIfChanged();
  }
}
