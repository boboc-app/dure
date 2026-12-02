// 로봇팔 노드 펌웨어.
// 지금은 서보 1개를 시리얼 명령으로 구동해 확인하는 단계다. 제어 채널(네트워크)은 그다음에 다시 붙인다.
// 명령은 kUsage, 관절 상태는 1초마다 시리얼로 출력한다. 서보와의 통신은 Joint가 맡는다.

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

constexpr const char* kUsage = "[cmd] on | off | move <rad> [ms] | stop  (move 기본 1000ms, 최대 60000ms)";

DeviceConfig config("/config.ini");
Joint joint(config);

bool parseAngle(const char* text, float& out) {
  char* end = nullptr;
  out = strtof(text, &end);
  return end != text && *end == '\0';  // NaN·무한대는 Joint가 거른다
}

bool parseDuration(const char* text, uint32_t& out) {
  if (*text < '0' || *text > '9') return false;  // strtoul은 부호를 받아들인다
  char* end = nullptr;
  const unsigned long value = strtoul(text, &end, 10);
  if (*end != '\0' || value > kMaxMoveMs) return false;
  out = uint32_t(value);
  return true;
}

// 명령 한 줄을 실행한다. 받은 줄을 먼저 되돌려 출력한다 (시리얼 모니터는 보통 입력을 보여 주지 않는다)
void runCommand(char* line) {
  Serial.printf("> %s\n", line);
  const char* name = strtok(line, " \t");
  const char* arg1 = strtok(nullptr, " \t");
  const char* arg2 = strtok(nullptr, " \t");
  const bool extra = strtok(nullptr, " \t") != nullptr;
  if (name == nullptr) return;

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
  joint.update(millis());

  static uint32_t lastStatusMs = 0;
  const uint32_t now = millis();
  if (now - lastStatusMs >= kStatusIntervalMs) {
    lastStatusMs = now;
    joint.printStatus();
  }
}
