#include "device_config.h"

#include <LittleFS.h>

bool DeviceConfig::load() {
  if (state_ != State::kNotLoaded) return state_ == State::kLoaded;
  state_ = State::kFailed;

  // 파일 시스템이 없어도 포맷하지 않는다 (설정 파일을 올리는 것은 uploadfs의 일)
  if (!LittleFS.begin(false)) {
    Serial.println("[config] 파일 시스템을 열지 못했다. `pio run -t uploadfs`로 설정 파일을 올린다");
    return false;
  }

  File file = LittleFS.open(path_, "r");
  if (!file) {
    Serial.printf("[config] %s가 없다. `pio run -t uploadfs`로 설정 파일을 올린다\n", path_);
    LittleFS.end();
    return false;
  }
  const size_t size = file.size();
  String text;
  if (size <= IniFile::kMaxTextSize) text = file.readString();
  file.close();
  LittleFS.end();  // 설정은 부팅 때 한 번만 읽는다

  if (size > IniFile::kMaxTextSize || text.length() != size) {
    Serial.printf("[config] %s: %u바이트를 넘거나 읽지 못했다\n", path_, unsigned(IniFile::kMaxTextSize));
    return false;
  }
  if (!ini_.parse(text.c_str(), text.length())) {
    Serial.printf("[config] %s %u행: %s\n", path_, unsigned(ini_.errorLine()), ini_.error());
    return false;
  }

  Serial.printf("[config] %s 읽음 (%u개 항목)\n", path_, unsigned(ini_.size()));
  state_ = State::kLoaded;
  return true;
}
