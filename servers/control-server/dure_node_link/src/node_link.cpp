#include "dure_node_link/node_link.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace dure::node_link {

NodeLink::NodeLink(uint32_t robot_id, std::string host, uint16_t port)
    : robot_id_(robot_id), host_(std::move(host)), port_(port) {}

NodeLink::~NodeLink() {
  if (fd_ >= 0) ::close(fd_);
}

bool NodeLink::open(std::string* error) {
  addrinfo hints{};
  hints.ai_family = AF_INET;
  hints.ai_socktype = SOCK_DGRAM;
  addrinfo* res = nullptr;
  const std::string port = std::to_string(port_);
  if (const int rc = ::getaddrinfo(host_.c_str(), port.c_str(), &hints, &res); rc != 0) {
    if (error) *error = std::string("getaddrinfo: ") + ::gai_strerror(rc);
    return false;
  }
  fd_ = ::socket(res->ai_family, res->ai_socktype | SOCK_NONBLOCK, 0);
  // connect: 이 로봇에서 온 패킷만 받고, 로봇마다 출발 포트가 달라진다
  const bool ok = fd_ >= 0 && ::connect(fd_, res->ai_addr, res->ai_addrlen) == 0;
  ::freeaddrinfo(res);
  if (!ok) {
    if (error) *error = std::string("socket/connect: ") + std::strerror(errno);
    return false;
  }
  return true;
}

void NodeLink::send(pb::Envelope& env) {
  env.set_version(kProtocolVersion);
  env.set_robot_id(robot_id_);
  env.set_seq(++seq_);
  env.set_timestamp_us(static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - t0_).count()));
  const std::string packet = encode(env);
  if (fd_ >= 0 && !packet.empty()) {
    // 노드가 꺼져 있으면 ECONNREFUSED가 날 수 있다. Stream이라 무시한다
    (void)::send(fd_, packet.data(), packet.size(), 0);
  }
}

void NodeLink::sendHeartbeat() {
  pb::Envelope env;
  env.mutable_heartbeat();
  send(env);
}

void NodeLink::sendEStop(int repeat) {
  for (int i = 0; i < repeat; ++i) {
    pb::Envelope env;
    env.mutable_estop();
    send(env);
  }
}

void NodeLink::poll(const StateCallback& on_state) {
  uint8_t buf[kMaxDatagramSize + 1];
  while (true) {
    const ssize_t n = ::recv(fd_, buf, sizeof(buf), 0);
    if (n < 0) return;  // EAGAIN 등
    const auto env = decode(buf, static_cast<size_t>(n));
    if (!env || env->version() != kProtocolVersion || env->robot_id() != robot_id_) continue;
    if (env->body_case() != pb::Envelope::kState) continue;  // Ack는 아직 쓰지 않음
    if (has_rx_seq_ && !seqNewer(env->seq(), last_rx_seq_)) continue;  // Stream: 오래된 seq 버림
    has_rx_seq_ = true;
    last_rx_seq_ = env->seq();
    has_rx_ = true;
    last_rx_ = Clock::now();
    on_state(env->state(), env->timestamp_us());
  }
}

bool NodeLink::alive(Clock::time_point now, std::chrono::milliseconds timeout) const {
  return has_rx_ && now - last_rx_ < timeout;
}

}  // namespace dure::node_link
