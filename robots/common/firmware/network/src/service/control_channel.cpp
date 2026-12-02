#include "service/control_channel.h"

#include <Arduino.h>

bool ControlChannel::begin() {
  socket_.close();
  if (!wifi_.ensureStarted()) return false;

  uint32_t robotId = 0;
  uint32_t port = 0;
  // 0은 proto3에서 "값 없음"과 구분되지 않아, robot_id를 빠뜨린 패킷을 받아들이게 되므로 쓰지 않는다
  if (!config_.getUint("node", "robot_id", robotId) || robotId == 0) {
    Serial.println("[control] 설정 node.robot_id: 1 이상의 정수가 필요하다");
    return false;
  }
  if (!config_.getUint("control", "port", port) || port == 0 || port > 65535) {
    Serial.println("[control] 설정 control.port: 1~65535 정수가 필요하다");
    return false;
  }
  robotId_ = robotId;

  if (!socket_.open(uint16_t(port))) return false;  // 이유는 UdpSocket이 출력한다

  Serial.printf("[control] robot_id=%lu, UDP %lu번 포트에서 수신\n", robotId_, port);
  return true;
}

bool ControlChannel::receive(RxPacket& out) {
  // WiFi 연결 상태로 막지 않는다. 끊겨 있으면 어차피 들어오는 것이 없고,
  // 막아 두면 끊기기 직전에 쌓인 패킷이 재접속 뒤에야 늦게 처리된다
  size_t length = 0;
  // 버퍼보다 긴 데이터그램은 버퍼 크기만큼 잘려서 돌아온다 → kTooLong
  while (socket_.receive(buf_, sizeof(buf_), length, out.remoteIp, out.remotePort)) {
    const DecodeResult result = decodePacket(buf_, length, robotId_, out.envelope);
    ++counts_[size_t(result)];
    if (result == DecodeResult::kOk) return true;
  }
  return false;
}
