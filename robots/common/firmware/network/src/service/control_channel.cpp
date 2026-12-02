#include "service/control_channel.h"

#include <lwip/sockets.h>
#include <unistd.h>

// 아두이노 WiFiUDP는 패킷마다 힙을 할당하므로 lwIP 소켓을 직접 쓰고 정적 버퍼로 받는다

ControlChannel::~ControlChannel() { closeSocket(); }

void ControlChannel::closeSocket() {
  if (fd_ < 0) return;
  close(fd_);
  fd_ = -1;
}

bool ControlChannel::begin() {
  closeSocket();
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

  fd_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (fd_ < 0) {
    Serial.println("[control] 소켓을 만들지 못했다");
    return false;
  }
  sockaddr_in addr = {};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(uint16_t(port));
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  if (bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    Serial.printf("[control] UDP %lu번 포트에 묶지 못했다\n", port);
    closeSocket();
    return false;
  }

  Serial.printf("[control] robot_id=%lu, UDP %lu번 포트에서 수신\n", robotId_, port);
  return true;
}

bool ControlChannel::receive(RxPacket& out) {
  // WiFi 연결 상태로 막지 않는다. 끊겨 있으면 어차피 들어오는 것이 없고,
  // 막아 두면 끊기기 직전에 쌓인 패킷이 재접속 뒤에야 늦게 처리된다
  if (fd_ < 0) return false;

  for (;;) {
    sockaddr_in from = {};
    socklen_t fromLen = sizeof(from);
    // 버퍼보다 긴 데이터그램은 버퍼 크기만큼 잘려서 돌아온다 → kTooLong
    const int len = recvfrom(fd_, buf_, sizeof(buf_), MSG_DONTWAIT,
                             reinterpret_cast<sockaddr*>(&from), &fromLen);
    if (len < 0) return false;  // 대기 중인 데이터그램 없음 (EWOULDBLOCK)

    const DecodeResult result = decodePacket(buf_, size_t(len), robotId_, out.envelope);
    ++counts_[size_t(result)];
    if (result != DecodeResult::kOk) continue;

    out.remoteIp = IPAddress(from.sin_addr.s_addr);
    out.remotePort = ntohs(from.sin_port);
    return true;
  }
}
