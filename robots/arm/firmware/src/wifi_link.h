#pragma once

// WiFi 스테이션 접속과 유지. 로봇 종류와 무관하다.
namespace wifi_link {

// secrets.h의 AP로 접속을 시작한다. 연결을 기다리지 않는다
void begin();

// loop()마다 호출한다. 연결 상태 변화를 기록하고, 오래 끊겨 있으면 재접속을 시도한다
void update();

}  // namespace wifi_link
