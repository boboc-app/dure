#pragma once
// 로봇 노드 1대와의 UDP 링크 (ROS 의존 없음)
//
// 지금 하는 일: 하트비트, 비상정지, State 수신
// TODO: Reliable 명령(MoveTo·Command) 재전송과 Ack 대기, StreamSetpoint

#include <chrono>
#include <cstdint>
#include <functional>
#include <string>

#include "dure_node_link/codec.hpp"

namespace dure::node_link {

class NodeLink {
 public:
  using Clock = std::chrono::steady_clock;
  using StateCallback = std::function<void(const pb::State&, uint64_t node_timestamp_us)>;

  NodeLink(uint32_t robot_id, std::string host, uint16_t port);
  ~NodeLink();
  NodeLink(const NodeLink&) = delete;
  NodeLink& operator=(const NodeLink&) = delete;

  bool open(std::string* error);

  void sendHeartbeat();
  void sendEStop(int repeat = 5);  // Ack 없이 여러 번 연달아 보낸다

  // 받을 수 있는 패킷을 모두 처리한다 (논블로킹). 새 State마다 콜백
  void poll(const StateCallback& on_state);

  bool alive(Clock::time_point now, std::chrono::milliseconds timeout) const;
  uint32_t robotId() const { return robot_id_; }
  const std::string& host() const { return host_; }
  uint16_t port() const { return port_; }

 private:
  void send(pb::Envelope& env);

  uint32_t robot_id_;
  std::string host_;
  uint16_t port_;
  int fd_ = -1;
  uint32_t seq_ = 0;
  Clock::time_point t0_ = Clock::now();

  bool has_rx_seq_ = false;
  uint32_t last_rx_seq_ = 0;
  bool has_rx_ = false;
  Clock::time_point last_rx_{};
};

}  // namespace dure::node_link
