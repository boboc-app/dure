#pragma once

#include <stdint.h>

// WiFi 스테이션 접속과 유지.
// 아두이노 전역 WiFi를 감싸므로 인스턴스는 하나만 만든다.
class WifiLink {
 public:
  WifiLink() = default;
  WifiLink(const WifiLink&) = delete;
  WifiLink& operator=(const WifiLink&) = delete;

  // AP로 접속을 시작한다. 연결을 기다리지 않는다
  void begin(const char* ssid, const char* password);

  // loop()마다 호출한다. 연결 상태 변화를 기록하고, 오래 끊겨 있으면 재접속을 시도한다
  void update();

  // begin() 이후 true. 이때부터 네트워크 스택(lwIP)이 초기화되어 소켓을 열 수 있다
  bool started() const { return started_; }

  // IP를 받아 통신할 수 있는 상태
  bool connected() const { return connected_; }

 private:
  bool started_ = false;
  bool connected_ = false;
  uint32_t lastAttemptMs_ = 0;  // 마지막 접속 시도 또는 끊김 시각
};
