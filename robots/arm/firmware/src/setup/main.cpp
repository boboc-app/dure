// 서보 ID 설정 펌웨어 (env servo-setup). 조립 전에 서보마다 ID를 정할 때 올린다.
// 버스에 물린 서보를 찾고(scan) ID를 바꾼다(setid). 관절 구동·설정 파일·제어 채널은 쓰지 않는다.
// 다 정했으면 로봇팔 노드 펌웨어(env arm)를 다시 올린다. 보드에 올린 설정 파일은 그대로 남는다.

#include <Arduino.h>
#include <string.h>

#include "console/serial_console.h"
#include "service/servo_setup.h"

namespace {

constexpr const char* kUsage = "[cmd] scan | setid <옛 ID> <새 ID>";

ServoSetup servoSetup;
SerialConsole console;

// 명령 한 줄을 실행한다
void runCommand(char* line) {
  const char* name = strtok(line, " \t");
  const char* arg1 = strtok(nullptr, " \t");
  const char* arg2 = strtok(nullptr, " \t");
  const bool extra = strtok(nullptr, " \t") != nullptr;
  if (name == nullptr) return;

  bool ok = false;
  if (strcmp(name, "scan") == 0 && arg1 == nullptr) {
    ok = servoSetup.scan();
  } else if (strcmp(name, "setid") == 0 && arg2 != nullptr && !extra) {
    uint32_t from = 0;
    uint32_t to = 0;
    if (!parseUint(arg1, from) || !parseUint(arg2, to)) {  // ID 범위는 ServoSetup 쪽에서 확인한다
      Serial.println(kUsage);
      return;
    }
    ok = servoSetup.changeId(from, to);
  } else {
    Serial.println(kUsage);
    return;
  }
  Serial.println(ok ? "[cmd] ok" : "[cmd] 실패");  // 결과와 실패 이유는 먼저 출력된다
}

}  // namespace

void setup() {
  Serial.begin(115200);
  Serial.println("\n[setup] 서보 ID 설정 펌웨어 시작. 다 정했으면 로봇팔 노드 펌웨어(env arm)를 다시 올린다");
  servoSetup.begin();
  Serial.println(kUsage);
}

void loop() {
  while (char* line = console.poll()) runCommand(line);
}
