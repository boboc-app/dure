// 로봇팔 노드 펌웨어.
// 지금은 서보 1개를 시리얼 명령으로 구동해 확인하는 단계다. 제어 채널(네트워크)은 그다음에 다시 붙인다.
// 명령은 kUsage, 관절 상태는 1초마다 시리얼로 출력한다. 서보와의 통신은 Joint가 맡는다.
// `demo`는 정해 둔 각도들을 차례로 지나며 서보를 돌리는 회전 예제다 (kDemoSteps).
// `scan`·`setid`는 버스에 물린 서보의 ID를 찾고 바꾼다 (조립 전에 서보마다 ID를 정할 때).

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>

#include "device_config.h"
#include "service/joint.h"

namespace {

constexpr uint32_t kStatusIntervalMs = 1000;
constexpr uint32_t kDefaultMoveMs = 1000;
constexpr uint32_t kMaxMoveMs = 60000;
constexpr size_t kMaxLineLength = 63;

constexpr const char* kUsage =
    "[cmd] on | off | move <rad> [ms] | stop | demo | scan | setid <옛 ID> <새 ID>  (move 기본 1000ms, 최대 60000ms)";

// 회전 예제의 단계. 목표가 한계를 벗어나면 Joint가 클램프한다
struct DemoStep {
  float target;         // 목표 각도 [rad]
  uint32_t durationMs;  // 보간 시간
};
constexpr DemoStep kDemoSteps[] = {{0.5f, 1000}, {1.0f, 1000}, {-0.3f, 2000}, {0.0f, 1000}};
constexpr size_t kDemoStepCount = sizeof(kDemoSteps) / sizeof(kDemoSteps[0]);
constexpr uint32_t kDemoSettleMs = 300;  // 보간이 끝난 뒤 서보가 따라오기를 기다리는 시간

DeviceConfig config("/config.ini");
Joint joint(config);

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
                step.target, (unsigned long)step.durationMs);
  demo.stepStartMs = nowMs;
  return joint.setTarget(step.target, step.durationMs, nowMs);
}

// 토크를 켜고 첫 단계를 시작한다. 이미 켜져 있던 토크는 끝나도 그대로 둔다
bool startDemo(uint32_t nowMs) {
  const bool torqueWasOn = joint.torqueEnabled();
  if (!joint.torqueOn()) return false;  // 이유는 Joint가 출력한다
  demo = Demo{true, !torqueWasOn, 0, 0};
  if (!startDemoStep(nowMs)) {
    demo.active = false;
    if (demo.ownsTorque) joint.torqueOff();
    return false;
  }
  return true;
}

// 진행 중이면 지금 지령 위치에서 멈춘다. 토크는 그대로 둔다
void cancelDemo() {
  if (!demo.active) return;
  demo.active = false;
  joint.hold();
  Serial.println("[demo] 중단: 지금 지령 위치에서 멈춘다");
}

// loop에서 계속 부른다. 단계마다 보간 시간에 여유를 더해 기다린 뒤 도착 각도를 출력하고 다음 단계로 간다
void updateDemo(uint32_t nowMs) {
  if (!demo.active) return;
  const DemoStep& step = kDemoSteps[demo.step];
  if (nowMs - demo.stepStartMs < step.durationMs + kDemoSettleMs) return;

  const JointState& state = joint.state();
  if (state.valid) {
    Serial.printf("[demo] %u/%u 도착: 지령 %.3f rad, 실제 %.3f rad\n", unsigned(demo.step + 1),
                  unsigned(kDemoStepCount), joint.setpoint(), state.position);
  } else {
    Serial.printf("[demo] %u/%u 도착: 지령 %.3f rad, 실제 위치는 읽지 못했다\n", unsigned(demo.step + 1),
                  unsigned(kDemoStepCount), joint.setpoint());
  }

  if (++demo.step < kDemoStepCount) {
    if (!startDemoStep(nowMs)) cancelDemo();
    return;
  }
  demo.active = false;
  if (demo.ownsTorque) joint.torqueOff();
  Serial.println("[demo] 끝");
}

bool parseAngle(const char* text, float& out) {
  char* end = nullptr;
  out = strtof(text, &end);
  return end != text && *end == '\0';  // NaN·무한대는 Joint가 거른다
}

// 부호 없는 10진 정수. 너무 큰 수는 strtoul이 ULONG_MAX(ESP32에서 UINT32_MAX)로 돌려준다
bool parseUint(const char* text, uint32_t& out) {
  if (*text < '0' || *text > '9') return false;  // strtoul은 부호를 받아들인다
  char* end = nullptr;
  const unsigned long value = strtoul(text, &end, 10);
  if (*end != '\0') return false;
  out = uint32_t(value);
  return true;
}

bool parseDuration(const char* text, uint32_t& out) { return parseUint(text, out) && out <= kMaxMoveMs; }

// 명령 한 줄을 실행한다. 받은 줄을 먼저 되돌려 출력한다 (시리얼 모니터는 보통 입력을 보여 주지 않는다)
void runCommand(char* line) {
  Serial.printf("> %s\n", line);
  const char* name = strtok(line, " \t");
  const char* arg1 = strtok(nullptr, " \t");
  const char* arg2 = strtok(nullptr, " \t");
  const bool extra = strtok(nullptr, " \t") != nullptr;
  if (name == nullptr) return;
  cancelDemo();  // 어떤 명령이든 진행 중인 예제를 멈춘다

  bool ok = false;
  if (strcmp(name, "on") == 0 && arg1 == nullptr) {
    ok = joint.torqueOn();
  } else if (strcmp(name, "off") == 0 && arg1 == nullptr) {
    ok = joint.torqueOff();
  } else if (strcmp(name, "stop") == 0 && arg1 == nullptr) {
    joint.hold();
    ok = true;
  } else if (strcmp(name, "move") == 0 && arg1 != nullptr && !extra) {
    float target = 0;
    uint32_t durationMs = kDefaultMoveMs;
    if (!parseAngle(arg1, target) || (arg2 != nullptr && !parseDuration(arg2, durationMs))) {
      Serial.println(kUsage);
      return;
    }
    ok = joint.setTarget(target, durationMs, millis());
  } else if (strcmp(name, "demo") == 0 && arg1 == nullptr) {
    ok = startDemo(millis());
  } else if (strcmp(name, "scan") == 0 && arg1 == nullptr) {
    ok = joint.scanServos();
  } else if (strcmp(name, "setid") == 0 && arg2 != nullptr && !extra) {
    uint32_t from = 0;
    uint32_t to = 0;
    if (!parseUint(arg1, from) || !parseUint(arg2, to)) {  // ID 범위는 Joint가 확인한다
      Serial.println(kUsage);
      return;
    }
    ok = joint.changeServoId(from, to);
  } else {
    Serial.println(kUsage);
    return;
  }
  Serial.println(ok ? "[cmd] ok" : "[cmd] 실패");  // 실패 이유는 Joint가 먼저 출력한다
}

// 시리얼에서 한 줄(CR 또는 LF로 끝남)씩 읽어 명령을 실행한다
void pollSerial() {
  static char line[kMaxLineLength + 1];
  static size_t length = 0;
  static bool tooLong = false;

  while (Serial.available() > 0) {
    const char c = char(Serial.read());
    if (c != '\r' && c != '\n') {
      if (length < kMaxLineLength) {
        line[length++] = c;
      } else {
        tooLong = true;
      }
      continue;
    }
    line[length] = '\0';
    if (tooLong) {
      Serial.printf("[cmd] %u자를 넘는 줄은 버린다\n", unsigned(kMaxLineLength));
    } else if (length > 0) {
      runCommand(line);
    }
    length = 0;
    tooLong = false;
  }
}

}  // namespace

void setup() {
  // 출력이 몰려도 loop(서보 제어 주기)가 시리얼 송신을 기다리며 막히지 않게 송신 버퍼를 둔다
  Serial.setTxBufferSize(2048);
  Serial.begin(115200);
  Serial.println("\n[node] 로봇팔 노드 시작 (서보 1개, 시리얼 명령)");

  joint.begin();  // 실패해도 멈추지 않는다. 명령은 이유를 출력하고 실패한다
  Serial.println(kUsage);
}

void loop() {
  pollSerial();
  const uint32_t now = millis();
  updateDemo(now);
  joint.update(now);

  static uint32_t lastStatusMs = 0;
  if (now - lastStatusMs >= kStatusIntervalMs) {
    lastStatusMs = now;
    joint.printStatus();
  }
}
