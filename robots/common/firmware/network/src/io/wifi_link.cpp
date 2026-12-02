#include "io/wifi_link.h"

#include <string.h>

namespace {

// 끊긴 채로 이 시간 동안 접속 시도·실패 소식이 없으면 직접 재접속을 시도한다
constexpr uint32_t kRetryMs = 10000;
constexpr uint32_t kRetryCheckMs = 1000;

constexpr size_t kMaxSsidLength = 32;
constexpr size_t kMaxPasswordLength = 64;

}  // namespace

bool WifiLink::ensureStarted() {
  if (started_) return true;
  if (!config_.load()) return false;

  const char* ssid = config_.get("wifi", "ssid");
  const char* password = config_.get("wifi", "password");
  if (ssid == nullptr || *ssid == '\0' || strlen(ssid) > kMaxSsidLength) {
    Serial.println("[wifi] 설정 wifi.ssid: 1~32바이트 문자열이 필요하다");
    return false;
  }
  if (password == nullptr) password = "";  // 비밀번호 없는 AP
  if (strlen(password) > kMaxPasswordLength) {
    Serial.println("[wifi] 설정 wifi.password: 64바이트 이하여야 한다");
    return false;
  }

  WiFi.onEvent([this](arduino_event_id_t event, arduino_event_info_t info) { onEvent(event, info); });
  WiFi.persistent(false);  // 접속 정보를 NVS에 쓰지 않는다
  WiFi.mode(WIFI_STA);
  // 모뎀 절전을 끈다. 켜 두면 AP가 패킷을 DTIM 주기(보통 100ms 이상)만큼 묶어 보내 명령 수신이 늦어진다
  WiFi.setSleep(false);
  lastAttemptMs_ = millis();
  WiFi.begin(ssid, password);  // ssid·password는 코어가 복사한다
  retryTicker_.attach_ms(kRetryCheckMs, [this] { checkReconnect(); });

  started_ = true;
  Serial.printf("[wifi] '%s' 접속 시도\n", ssid);
  return true;
}

// WiFi 이벤트 태스크에서 불린다
void WifiLink::onEvent(arduino_event_id_t event, arduino_event_info_t info) {
  switch (event) {
    case ARDUINO_EVENT_WIFI_STA_GOT_IP:
      connected_ = true;
      Serial.printf("[wifi] 연결됨 IP=%s RSSI=%d\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
      break;
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED: {
      const bool wasConnected = connected_.exchange(false);
      lastAttemptMs_ = millis();  // 코어의 자동 재접속이 이어서 시도할 수 있으니 기다려 준다
      const auto reason = wifi_err_reason_t(info.wifi_sta_disconnected.reason);
      Serial.printf("[wifi] %s (%s)\n", wasConnected ? "끊김" : "접속 실패", WiFi.STA.disconnectReasonName(reason));
      break;
    }
    case ARDUINO_EVENT_WIFI_STA_LOST_IP:
      connected_ = false;
      break;
    default:
      break;
  }
}

// 타이머 태스크에서 불린다.
// 코어의 자동 재접속은 일부 사유(예: AUTH_FAIL)에서는 다시 시도하지 않으므로 직접 보충한다
void WifiLink::checkReconnect() {
  const uint32_t now = millis();
  if (connected_ || now - lastAttemptMs_ < kRetryMs) return;
  lastAttemptMs_ = now;
  Serial.println("[wifi] 재접속 시도");
  WiFi.reconnect();
}
