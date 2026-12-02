// 로봇팔 노드 펌웨어.
// 지금은 제어 채널로 받은 명령으로 서보 1개를 구동한다. 받은 패킷, 명령 결과, 서보 상태는 시리얼로 출력한다.
// 안전 상태(타임아웃 등)와 State·Ack 송신은 아직 없다.

#include <Arduino.h>

#include "control_channel.h"
#include "device_config.h"
#include "joint.h"
#include "sts_bus.h"
#include "sts_servo.h"
#include "wifi_link.h"

namespace {

// Waveshare Bus Servo Adapter (A)의 UART 헤더(점퍼 A)에 같은 이름끼리 잇는다: TX→TXD, RX→RXD (UART1)
constexpr int8_t kServoTxPin = 17;
constexpr int8_t kServoRxPin = 18;
constexpr uint32_t kServoBaud = 1000000;  // Feetech STS 계열 공장 기본값

constexpr uint32_t kStatsIntervalMs = 5000;
constexpr uint32_t kJointPrintIntervalMs = 1000;

// 설정은 처음 필요할 때 읽고, WiFi는 처음 쓰는 채널이 시작시킨다
DeviceConfig config("/config.ini");
WifiLink wifi(config);
ControlChannel control(wifi, config);
// 서보 종류를 바꿀 때는 servo만 다른 PositionServo 구현으로 바꾼다
StsBus servoBus(Serial1);
StsServo servo(servoBus, config);
Joint joint(servo, config);
RxPacket packet;

// 비상정지를 받으면 ESTOP_RELEASE가 올 때까지 토크 켜기와 이동 명령을 거부한다.
// 안전 상태(IDLE/ACTIVE/TIMEOUT/ESTOP/FAULT)를 넣을 때 그쪽으로 옮긴다
bool estopLatched = false;
// 마지막으로 받은 Reliable 명령. 같은 cmd_id는 재전송이므로 다시 적용하지 않는다
uint32_t lastCmdId = 0;

const char* ackResultName(AckResult result) {
  switch (result) {
    case dure_node_v1_AckResult_ACK_RESULT_OK: return "ok";
    case dure_node_v1_AckResult_ACK_RESULT_REJECTED: return "rejected";
    case dure_node_v1_AckResult_ACK_RESULT_INVALID: return "invalid";
    default: return "?";
  }
}

void printTargets(const float* targets, pb_size_t count) {
  Serial.print('[');
  for (pb_size_t i = 0; i < count; ++i) Serial.printf(i == 0 ? "%.3f" : ", %.3f", targets[i]);
  Serial.print(']');
}

void printPacket(const RxPacket& p) {
  const Envelope& env = p.envelope;
  Serial.printf("[control] %s:%u seq=%lu ", p.remoteIp.toString().c_str(), p.remotePort, env.seq);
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

// Reliable 명령(MoveTo, Command)을 적용해도 되는가. 재전송과 cmd_id 0(없음)은 적용하지 않는다
bool acceptCmdId(uint32_t cmdId) {
  if (cmdId == 0) {
    Serial.println("[node] cmd_id=0 → invalid");
    return false;
  }
  if (cmdId == lastCmdId) {
    Serial.printf("[node] cmd_id=%lu 재전송: 다시 적용하지 않는다\n", cmdId);
    return false;
  }
  lastCmdId = cmdId;
  return true;
}

AckResult applyCommand(dure_node_v1_CommandKind kind) {
  switch (kind) {
    case dure_node_v1_CommandKind_COMMAND_KIND_TORQUE_ON:
      return estopLatched ? dure_node_v1_AckResult_ACK_RESULT_REJECTED : joint.torqueOn();
    case dure_node_v1_CommandKind_COMMAND_KIND_TORQUE_OFF:
      return joint.torqueOff();
    case dure_node_v1_CommandKind_COMMAND_KIND_ESTOP_RELEASE:
      if (estopLatched) Serial.println("[node] 비상정지 해제");
      estopLatched = false;
      return dure_node_v1_AckResult_ACK_RESULT_OK;
    default:
      return dure_node_v1_AckResult_ACK_RESULT_INVALID;
  }
}

// MoveTo와 StreamSetpoint는 같은 보간기로 들어간다
AckResult applyTarget(const float* targets, pb_size_t count, uint32_t durationMs) {
  if (estopLatched) return dure_node_v1_AckResult_ACK_RESULT_REJECTED;
  return joint.setTarget(targets, count, durationMs, millis());
}

void handlePacket(const Envelope& env) {
  switch (env.which_body) {
    case dure_node_v1_Envelope_move_to_tag: {
      const auto& m = env.body.move_to;
      if (!acceptCmdId(m.cmd_id)) break;
      const AckResult result = applyTarget(m.targets, m.targets_count, m.duration_ms);
      Serial.printf("[node] cmd_id=%lu → %s\n", m.cmd_id, ackResultName(result));
      break;
    }
    case dure_node_v1_Envelope_stream_setpoint_tag: {
      const auto& s = env.body.stream_setpoint;
      const AckResult result = applyTarget(s.targets, s.targets_count, s.duration_ms);
      // Stream은 자주 오므로 거부될 때만 출력한다
      if (result != dure_node_v1_AckResult_ACK_RESULT_OK) {
        Serial.printf("[node] StreamSetpoint → %s\n", ackResultName(result));
      }
      break;
    }
    case dure_node_v1_Envelope_command_tag: {
      const auto& c = env.body.command;
      if (!acceptCmdId(c.cmd_id)) break;
      Serial.printf("[node] cmd_id=%lu → %s\n", c.cmd_id, ackResultName(applyCommand(c.kind)));
      break;
    }
    case dure_node_v1_Envelope_estop_tag:
      // 토크는 유지한 채 지금 지령 위치에서 멈춘다
      if (!estopLatched) Serial.println("[node] 비상정지: 지금 위치에서 멈추고 ESTOP_RELEASE까지 이동 명령을 거부한다");
      estopLatched = true;
      joint.hold();
      break;
    default:  // Heartbeat: 아직 하는 일이 없다 (명령 타임아웃을 넣을 때 쓴다)
      break;
  }
}

// 관절·서보 상태. 응답이 없으면 마지막으로 읽은 값 대신 '-'
void printJoint() {
  if (!joint.started()) return;
  const JointState& st = joint.state();
  Serial.printf("[joint] torque=%s", joint.torqueEnabled() ? "on" : "off");
  if (st.valid) {
    Serial.printf(" raw=%ld", long(st.servo.position));
    if (joint.calibrated()) Serial.printf(" rad=%.3f", st.position);
    Serial.printf(" load=%.2f temp=%d volt=%.1f status=0x%02x", st.servo.load, st.servo.temperatureC,
                  st.servo.voltage, unsigned(st.servo.status));
  } else {
    Serial.print(" -");
  }
  Serial.printf(" | servo id=%u", servo.id());
  for (size_t i = 0; i < size_t(ServoResult::kCount); ++i) {
    const ServoResult r = ServoResult(i);
    Serial.printf(" %s=%lu", servoResultName(r), servoBus.count(r));
  }
  Serial.println();
}

// 버려진 데이터그램을 확인할 수 있게, 결과별 누적 수가 바뀌었을 때만 출력한다
void printStatsIfChanged() {
  static uint32_t lastTotal = 0;
  uint32_t total = 0;
  for (size_t i = 0; i < size_t(DecodeResult::kCount); ++i) total += control.count(DecodeResult(i));
  if (total == lastTotal) return;
  lastTotal = total;

  Serial.print("[control] 누적");
  for (size_t i = 0; i < size_t(DecodeResult::kCount); ++i) {
    const DecodeResult r = DecodeResult(i);
    Serial.printf(" %s=%lu", decodeResultName(r), control.count(r));
  }
  Serial.println();
}

}  // namespace

void setup() {
  // 출력이 몰려도 loop(서보 제어 주기)가 시리얼 송신을 기다리며 막히지 않게 송신 버퍼를 둔다
  Serial.setTxBufferSize(2048);
  Serial.begin(115200);
  Serial.println("\n[node] 로봇팔 노드 시작");

  servoBus.begin(kServoBaud, kServoRxPin, kServoTxPin);
  // 서보 설정이 틀리면 관절을 시작하지 않는다 (관절 명령은 거부된다)
  if (servo.begin()) joint.begin();

  // 실패해도 멈추지 않는다. 명령을 받지 못한 채 움직이지 않고 있는다
  if (!control.begin()) Serial.println("[node] 제어 채널을 열지 못했다. 위의 설정 오류를 확인한다");
}

void loop() {
  while (control.receive(packet)) {
    printPacket(packet);
    handlePacket(packet.envelope);
  }
  joint.update(millis());

  const uint32_t now = millis();
  static uint32_t lastStatsMs = 0;
  if (now - lastStatsMs >= kStatsIntervalMs) {
    lastStatsMs = now;
    printStatsIfChanged();
  }
  static uint32_t lastJointPrintMs = 0;
  if (now - lastJointPrintMs >= kJointPrintIntervalMs) {
    lastJointPrintMs = now;
    printJoint();
  }
}
