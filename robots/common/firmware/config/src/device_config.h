#pragma once

// 보드의 플래시 파일 시스템(LittleFS)에 올린 INI 설정 파일.
// 처음 필요한 모듈이 load()를 부를 때 한 번 읽고, 이후에는 읽기 전용이다.
// 각 모듈은 자기 섹션만 읽고 값 검사도 스스로 한다.

#include "ini_file.h"

class DeviceConfig {
 public:
  // path는 파일 시스템 루트 기준 (프로젝트 data/config.ini → "/config.ini")
  explicit DeviceConfig(const char* path) : path_(path) {}

  DeviceConfig(const DeviceConfig&) = delete;
  DeviceConfig& operator=(const DeviceConfig&) = delete;

  // 처음 부를 때만 파일을 읽고, 이후에는 그 결과를 돌려준다. 실패 이유는 시리얼로 출력한다
  bool load();

  // load() 전이거나 실패했으면 항목이 없다 (nullptr / false)
  const char* get(const char* section, const char* key) const { return ini_.get(section, key); }
  bool getUint(const char* section, const char* key, uint32_t& out) const {
    return ini_.getUint(section, key, out);
  }

 private:
  enum class State : uint8_t { kNotLoaded, kLoaded, kFailed };

  const char* path_;
  State state_ = State::kNotLoaded;
  IniFile ini_;
};
