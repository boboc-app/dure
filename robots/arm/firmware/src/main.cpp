// 로봇팔 노드 펌웨어.
// 지금은 관절(서보) 여러 개를 시리얼 명령으로 구동해 확인하는 단계다. 제어 채널(네트워크)은 그다음에 다시 붙인다.
// 명령은 kUsage, 관절 상태는 1초마다 시리얼로 출력한다. 관절과 서보는 Arm이 맡는다 (main은 Arm만 안다).
// 관절은 서보 ID로 가리킨다 (move <서보 ID> ...). move의 각도는 도 [deg]로 받아 라디안으로 바꿔 Arm에 넘긴다.
// `demo`는 정해 둔 각도들을 차례로 지나며 서보 하나를 돌리는 회전 예제다 (kDemoServoId, kDemoSteps).
// 서보 ID 설정은 별도 펌웨어다 (src/setup/main.cpp, env servo-setup).

#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "console/serial_console.h"
#include "device_config.h"
#include "service/arm.h"

namespace {

constexpr uint32_t kStatusIntervalMs = 1000;
constexpr uint32_t kDefaultMoveMs = 1000;
constexpr uint32_t kMaxMoveMs = 60000;
constexpr float kRadianPerDegree = float(M_PI) / 180.0f;

constexpr const char* kUsage =
    "[cmd] on | off | move <서보 ID> <deg> [ms] | stop | demo  (move 기본 1000ms, 최대 60000ms)";

// 회전 예제의 단계. 목표가 한계를 벗어나면 Joint가 클램프한다
struct DemoStep {
  float targetRadian;   // 목표 각도 [rad]
  uint32_t durationMs;  // 보간 시간
};
constexpr DemoStep kDemoSteps[] = {{0.5f, 1000}, {1.0f, 1000}, {-0.3f, 2000}, {0.0f, 1000}};
constexpr size_t kDemoStepCount = sizeof(kDemoSteps) / sizeof(kDemoSteps[0]);
constexpr uint32_t kDemoSettleMs = 300;  // 보간이 끝난 뒤 서보가 따라오기를 기다리는 시간
constexpr uint32_t kDemoServoId = 1;     // 예제가 돌리는 관절의 서보 ID. 나머지 관절은 제자리에 둔다

DeviceConfig config("/config.ini");
Arm arm(config);
SerialConsole console;

// 진행 중인 회전 예제
struct Demo {
  bool active = false;
  bool ownsTorque = false;  // 예제가 토크를 켰으면 끝날 때 끈다
  size_t step = 0;
  uint32_t stepStartMs = 0;
};
Demo demo;

bool startDemoStep(uint32_t nowMs) {
  const DemoStep& step = kDemoSteps[demo.step];
  Serial.printf("[demo] %u/%u: %.3f rad로 %lums 동안 이동\n", unsigned(demo.step + 1), unsigned(kDemoStepCount),
                step.targetRadian, (unsigned long)step.durationMs);
  demo.stepStartMs = nowMs;
  return arm.setTarget(kDemoServoId, step.targetRadian, step.durationMs, nowMs);
}

// 토크를 켜고 첫 단계를 시작한다. 이미 켜져 있던 토크는 끝나도 그대로 둔다
bool startDemo(uint32_t nowMs) {
  const bool torqueWasOn = arm.torqueEnabled();
  if (!arm.torqueOn()) return false;  // 이유는 Arm이 출력한다
  demo = Demo{true, !torqueWasOn, 0, 0};
  if (!startDemoStep(nowMs)) {
    demo.active = false;
    if (demo.ownsTorque) arm.torqueOff();
    return false;
  }
  return true;
}

// 진행 중이면 지금 지령 위치에서 멈춘다. 토크는 그대로 둔다
void cancelDemo() {
  if (!demo.active) return;
  demo.active = false;
  arm.hold();
  Serial.println("[demo] 중단: 지금 지령 위치에서 멈춘다");
}

// loop에서 계속 부른다. 단계마다 보간 시간에 여유를 더해 기다린 뒤 도착 각도를 출력하고 다음 단계로 간다
void updateDemo(uint32_t nowMs) {
  if (!demo.active) return;
  const DemoStep& step = kDemoSteps[demo.step];
  if (nowMs - demo.stepStartMs < step.durationMs + kDemoSettleMs) return;

  const JointState* state = arm.state(kDemoServoId);
  if (state != nullptr && state->valid) {
    Serial.printf("[demo] %u/%u 도착: 지령 %.3f rad, 실제 %.3f rad\n", unsigned(demo.step + 1),
                  unsigned(kDemoStepCount), arm.setpoint(kDemoServoId), state->position);
  } else {
    Serial.printf("[demo] %u/%u 도착: 지령 %.3f rad, 실제 위치는 읽지 못했다\n", unsigned(demo.step + 1),
                  unsigned(kDemoStepCount), arm.setpoint(kDemoServoId));
  }

  if (++demo.step < kDemoStepCount) {
    if (!startDemoStep(nowMs)) cancelDemo();
    return;
  }
  demo.active = false;
  if (demo.ownsTorque) arm.torqueOff();
  Serial.println("[demo] 끝");
}

bool parseAngle(const char* text, float& out) {
  char* end = nullptr;
  out = strtof(text, &end);
  return end != text && *end == '\0';  // NaN·무한대는 Joint가 거른다
}

bool parseDuration(const char* text, uint32_t& out) { return parseUint(text, out) && out <= kMaxMoveMs; }

// 명령 한 줄을 실행한다
void runCommand(char* line) {
  const char* name = strtok(line, " \t");
  const char* arg1 = strtok(nullptr, " \t");
  const char* arg2 = strtok(nullptr, " \t");
  const char* arg3 = strtok(nullptr, " \t");
  const bool extra = strtok(nullptr, " \t") != nullptr;
  if (name == nullptr) return;
  cancelDemo();  // 어떤 명령이든 진행 중인 예제를 멈춘다

  bool ok = false;
  if (strcmp(name, "on") == 0 && arg1 == nullptr) {
    ok = arm.torqueOn();
  } else if (strcmp(name, "off") == 0 && arg1 == nullptr) {
    ok = arm.torqueOff();
  } else if (strcmp(name, "stop") == 0 && arg1 == nullptr) {
    arm.hold();
    ok = true;
  } else if (strcmp(name, "move") == 0 && arg2 != nullptr && !extra) {
    uint32_t servoId = 0;  // 그 ID의 관절이 있는지는 Arm이 확인한다
    float targetDegree = 0;
    uint32_t durationMs = kDefaultMoveMs;
    if (!parseUint(arg1, servoId) || !parseAngle(arg2, targetDegree) ||
        (arg3 != nullptr && !parseDuration(arg3, durationMs))) {
      Serial.println(kUsage);
      return;
    }
    ok = arm.setTarget(servoId, targetDegree * kRadianPerDegree, durationMs, millis());
  } else if (strcmp(name, "demo") == 0 && arg1 == nullptr) {
    ok = startDemo(millis());
  } else {
    Serial.println(kUsage);
    return;
  }
  Serial.println(ok ? "[cmd] ok" : "[cmd] 실패");  // 실패 이유는 Arm·Joint가 먼저 출력한다
}

}  // namespace

void setup() {
  // 출력이 몰려도 loop(서보 제어 주기)가 시리얼 송신을 기다리며 막히지 않게 송신 버퍼를 둔다
  Serial.setTxBufferSize(2048);
  Serial.begin(115200);
  Serial.println("\n[node] 로봇팔 노드 시작 (시리얼 명령)");

  arm.begin();  // 실패해도 멈추지 않는다. 명령은 이유를 출력하고 실패한다
  Serial.println(kUsage);
}

void loop() {
  while (char* line = console.poll()) runCommand(line);
  const uint32_t now = millis();
  updateDemo(now);
  arm.update(now);

  static uint32_t lastStatusMs = 0;
  if (now - lastStatusMs >= kStatusIntervalMs) {
    lastStatusMs = now;
    arm.printStatus();
  }
}
