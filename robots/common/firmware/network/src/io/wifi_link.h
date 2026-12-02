#pragma once

#include <Ticker.h>
#include <WiFi.h>

#include <atomic>

#include "device_config.h"

// WiFi 스테이션 접속과 유지. 설정 파일의 [wifi] 섹션을 쓴다.
// 아두이노 전역 WiFi를 감싸므로 인스턴스는 하나만 만든다.
// ControlChannel이 갖고 ensureStarted()로 시작시키며, 이후 연결 유지는 WiFi 이벤트와 타이머가 맡는다 (주기 호출 불필요).
class WifiLink {
 public:
  explicit WifiLink(DeviceConfig& config) : config_(config) {}

  WifiLink(const WifiLink&) = delete;
  WifiLink& operator=(const WifiLink&) = delete;

  // 처음 부를 때 접속을 시작하고, 이후에는 결과만 돌려준다. 연결은 기다리지 않는다.
  // 설정이 없거나 틀리면 false
  bool ensureStarted();

  // IP를 받아 통신할 수 있는 상태
  bool connected() const { return connected_; }

 private:
  void onEvent(arduino_event_id_t event, arduino_event_info_t info);
  void checkReconnect();

  DeviceConfig& config_;
  bool started_ = false;
  Ticker retryTicker_;
  // WiFi 이벤트 태스크·타이머 태스크·loop가 함께 쓴다
  std::atomic<bool> connected_{false};
  std::atomic<uint32_t> lastAttemptMs_{0};  // 마지막 접속 시도 또는 실패 시각
};
