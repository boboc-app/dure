#include "wifi_link.h"

#include <WiFi.h>

#include "config.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "src/secrets.h가 없다. src/secrets.example.h를 복사해 WiFi 정보를 채운다"
#endif

namespace wifi_link {
namespace {

bool connected = false;
uint32_t lastAttemptMs = 0;  // 마지막 접속 시도 또는 끊김 시각

}  // namespace

void begin() {
  WiFi.persistent(false);  // 접속 정보를 플래시(NVS)에 쓰지 않는다
  WiFi.mode(WIFI_STA);
  // 모뎀 절전을 끈다. 켜 두면 AP가 패킷을 DTIM 주기(보통 100ms 이상)만큼 묶어 보내 명령 수신이 늦어진다
  WiFi.setSleep(false);
  WiFi.begin(secrets::kWifiSsid, secrets::kWifiPassword);
  lastAttemptMs = millis();
  Serial.printf("[wifi] '%s' 접속 시도\n", secrets::kWifiSsid);
}

void update() {
  const uint32_t now = millis();
  const bool isConnected = WiFi.status() == WL_CONNECTED;  // IP를 받은 뒤에야 WL_CONNECTED

  if (isConnected != connected) {
    connected = isConnected;
    if (connected) {
      Serial.printf("[wifi] 연결됨 IP=%s RSSI=%d\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
    } else {
      Serial.println("[wifi] 끊김");
      lastAttemptMs = now;  // 먼저 코어의 자동 재접속에 맡긴다
    }
  }

  // 코어의 자동 재접속은 일부 사유(예: AUTH_FAIL)에서는 다시 시도하지 않으므로 직접 보충한다
  if (!connected && now - lastAttemptMs >= config::kWifiRetryMs) {
    Serial.println("[wifi] 재접속 시도");
    WiFi.reconnect();
    lastAttemptMs = now;
  }
}

}  // namespace wifi_link
