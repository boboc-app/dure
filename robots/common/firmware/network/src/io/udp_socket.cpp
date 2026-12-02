#include "io/udp_socket.h"

#include <Arduino.h>
#include <lwip/sockets.h>
#include <unistd.h>

bool UdpSocket::open(uint16_t port) {
  close();
  fd_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (fd_ < 0) {
    Serial.println("[udp] 소켓을 만들지 못했다");
    return false;
  }
  sockaddr_in addr = {};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  if (bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    Serial.printf("[udp] %u번 포트에 묶지 못했다\n", unsigned(port));
    close();
    return false;
  }
  return true;
}

void UdpSocket::close() {
  if (fd_ < 0) return;
  ::close(fd_);
  fd_ = -1;
}

bool UdpSocket::receive(uint8_t* buf, size_t capacity, size_t& length, IPAddress& fromIp, uint16_t& fromPort) {
  if (fd_ < 0) return false;
  sockaddr_in from = {};
  socklen_t fromLen = sizeof(from);
  const int len = recvfrom(fd_, buf, capacity, MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&from), &fromLen);
  if (len < 0) return false;  // 대기 중인 데이터그램 없음 (EWOULDBLOCK)

  length = size_t(len);
  fromIp = IPAddress(from.sin_addr.s_addr);
  fromPort = ntohs(from.sin_port);
  return true;
}
