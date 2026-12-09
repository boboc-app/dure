#pragma once

// UDP 소켓 하나: 상대(호스트:포트) 하나를 정해 데이터그램을 주고받는다.
// 로컬 포트는 OS가 고른다. 상대를 정해 두므로(connect) 그 주소에서 온 데이터그램만 받는다.
// 보내기도 받기도 기다리지 않는다.

#include <cstddef>
#include <cstdint>
#include <string>

class UdpSocket {
 public:
  UdpSocket() = default;
  ~UdpSocket() { close(); }

  // 복사하면 두 객체가 같은 소켓을 쥐고 각자 닫게 된다
  UdpSocket(const UdpSocket&) = delete;
  UdpSocket& operator=(const UdpSocket&) = delete;

  // host(IP 또는 이름)의 port를 상대로 연다. 열려 있던 소켓은 먼저 닫는다.
  // 실패하면 error에 이유를 채우고 false
  bool open(const std::string& host, uint16_t port, std::string& error);
  void close();

  // 데이터그램 하나를 보낸다. 보내지 못했거나 열려 있지 않으면 false
  bool send(const uint8_t* data, size_t length);

  // 데이터그램 하나를 buf에 받는다. 대기 중인 것이 없거나 열려 있지 않으면 false.
  // capacity보다 긴 데이터그램은 capacity만큼 잘리고 나머지는 버려진다 (length = capacity)
  bool receive(uint8_t* buf, size_t capacity, size_t& length);

 private:
  int fd_ = -1;
};
