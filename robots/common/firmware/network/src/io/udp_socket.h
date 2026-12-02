#pragma once

// UDP 소켓 하나: 포트에 묶어 데이터그램을 받는다.
// 아두이노 WiFiUDP는 패킷마다 힙을 할당하므로 lwIP 소켓을 직접 쓰고, 받은 데이터그램은 부르는 쪽 버퍼에 담는다.
// 모든 주소(INADDR_ANY)에 묶으므로 WiFi 재접속·IP 변경 뒤에도 다시 열지 않고 그대로 쓴다.

#include <IPAddress.h>
#include <stddef.h>
#include <stdint.h>

class UdpSocket {
 public:
  UdpSocket() = default;
  ~UdpSocket() { close(); }

  // 복사하면 두 객체가 같은 소켓을 쥐고 각자 닫게 된다
  UdpSocket(const UdpSocket&) = delete;
  UdpSocket& operator=(const UdpSocket&) = delete;

  // port에 묶어 연다. 열려 있던 소켓은 먼저 닫는다. 실패하면 이유를 시리얼로 출력하고 false
  bool open(uint16_t port);
  void close();

  // 기다리지 않고 데이터그램 하나를 buf에 받는다. 대기 중인 것이 없거나 열려 있지 않으면 false.
  // capacity보다 긴 데이터그램은 capacity만큼 잘리고 나머지는 버려진다 (length = capacity)
  bool receive(uint8_t* buf, size_t capacity, size_t& length, IPAddress& fromIp, uint16_t& fromPort);

 private:
  int fd_ = -1;
};
