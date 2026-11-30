#include "node_udp.h"

#include <lwip/sockets.h>
#include <unistd.h>

// 아두이노 WiFiUDP는 패킷마다 힙을 할당하므로 lwIP 소켓을 직접 쓰고 정적 버퍼로 받는다

NodeUdp::~NodeUdp() { closeSocket(); }

void NodeUdp::closeSocket() {
  if (fd_ < 0) return;
  close(fd_);
  fd_ = -1;
}

bool NodeUdp::begin(uint16_t port, uint32_t robotId) {
  closeSocket();
  if (!wifi_.started()) return false;  // 네트워크 스택이 초기화되기 전에는 소켓을 열 수 없다
  robotId_ = robotId;

  fd_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (fd_ < 0) return false;

  sockaddr_in addr = {};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  if (bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    closeSocket();
    return false;
  }
  return true;
}

bool NodeUdp::receive(RxPacket& out) {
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
