#include "node_udp.h"

#include <lwip/sockets.h>
#include <unistd.h>

// 아두이노 WiFiUDP는 패킷마다 힙을 할당하므로 lwIP 소켓을 직접 쓰고 정적 버퍼로 받는다

bool NodeUdp::begin(uint16_t port, uint32_t robotId) {
  robotId_ = robotId;

  fd_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (fd_ < 0) return false;

  sockaddr_in addr = {};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  addr.sin_addr.s_addr = htonl(INADDR_ANY);  // IP가 바뀌어도(재접속, DHCP) 그대로 받는다
  if (bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    close(fd_);
    fd_ = -1;
    return false;
  }
  return true;
}

bool NodeUdp::receive(RxPacket& out) {
  if (fd_ < 0) return false;

  for (;;) {
    sockaddr_in from = {};
    socklen_t fromLen = sizeof(from);
    // 버퍼보다 긴 데이터그램은 잘려서 버퍼 크기만큼 돌아온다 → kTooLong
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
