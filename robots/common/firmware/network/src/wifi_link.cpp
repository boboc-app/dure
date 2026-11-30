#include "wifi_link.h"

#include <WiFi.h>

namespace {

// 끊긴 채로 이 시간이 지나면 직접 재접속을 시도한다
constexpr uint32_t kRetryMs = 10000;

}  // namespace

void WifiLink::begin(const char* ssid, const char* password) {
  WiFi.persistent(false);  // 접속 정보를 플래시(NVS)에 쓰지 않는다
  WiFi.mode(WIFI_STA);
  // 모뎀 절전을 끈다. 켜 두면 AP가 패킷을 DTIM 주기(보통 100ms 이상)만큼 묶어 보내 명령 수신이 늦어진다
  WiFi.setSleep(false);
  WiFi.begin(ssid, password);
  started_ = true;
  lastAttemptMs_ = millis();
  Serial.printf("[wifi] '%s' 접속 시도\n", ssid);
}

void WifiLink::update() {
  const uint32_t now = millis();
  const bool isConnected = WiFi.status() == WL_CONNECTED;  // IP를 받은 뒤에야 WL_CONNECTED

  if (isConnected != connected_) {
    connected_ = isConnected;
    if (connected_) {
      Serial.printf("[wifi] 연결됨 IP=%s RSSI=%d\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
    } else {
      Serial.println("[wifi] 끊김");
      lastAttemptMs_ = now;  // 먼저 코어의 자동 재접속에 맡긴다
    }
  }

  // 코어의 자동 재접속은 일부 사유(예: AUTH_FAIL)에서는 다시 시도하지 않으므로 직접 보충한다
  if (!connected_ && now - lastAttemptMs_ >= kRetryMs) {
    Serial.println("[wifi] 재접속 시도");
    WiFi.reconnect();
    lastAttemptMs_ = now;
  }
}
