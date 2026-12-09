#include "io/udp_socket.h"

#include <netdb.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

bool UdpSocket::open(const std::string& host, uint16_t port, std::string& error) {
  close();

  addrinfo hints{};
  hints.ai_family = AF_INET;
  hints.ai_socktype = SOCK_DGRAM;
  addrinfo* found = nullptr;
  const int rc = ::getaddrinfo(host.c_str(), std::to_string(port).c_str(), &hints, &found);
  if (rc != 0) {
    error = "주소를 찾지 못했다: " + host + " (" + ::gai_strerror(rc) + ")";
    return false;
  }

  fd_ = ::socket(found->ai_family, found->ai_socktype | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  const bool ok = fd_ >= 0 && ::connect(fd_, found->ai_addr, found->ai_addrlen) == 0;
  if (!ok) error = std::string("UDP 소켓을 열지 못했다: ") + std::strerror(errno);
  ::freeaddrinfo(found);
  if (!ok) close();
  return ok;
}

void UdpSocket::close() {
  if (fd_ < 0) return;
  ::close(fd_);
  fd_ = -1;
}

bool UdpSocket::send(const uint8_t* data, size_t length) {
  if (fd_ < 0) return false;
  // 앞서 보낸 것이 닿지 않았으면(상대 포트가 닫혀 있다) 그 알림이 ECONNREFUSED로 돌아온다
  return ::send(fd_, data, length, 0) == ssize_t(length);
}

bool UdpSocket::receive(uint8_t* buf, size_t capacity, size_t& length) {
  if (fd_ < 0) return false;
  for (;;) {
    const ssize_t n = ::recv(fd_, buf, capacity, 0);
    if (n >= 0) {
      length = size_t(n);
      return true;
    }
    // ECONNREFUSED는 보낸 것이 닿지 않았다는 알림이지 받을 것이 없다는 뜻이 아니다. 한 번 알리면 지워진다
    if (errno != EINTR && errno != ECONNREFUSED) return false;  // EAGAIN: 대기 중인 것이 없다
  }
}
