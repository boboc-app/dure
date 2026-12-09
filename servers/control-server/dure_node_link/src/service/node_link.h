#pragma once

// 노드 링크: 로봇 노드 1개와 노드 UDP 프로토콜(protocol/node-udp)로 주고받는다. 펌웨어 ControlChannel의 맞은편이다.
// UDP 소켓(UdpSocket)은 이 링크가 갖고 관리한다. 쓰는 쪽(ROS 노드)은 NodeLink만 알고, 이 아래로는 ROS에 의존하지 않는다.
//
// - 다른 패킷을 보내지 않은 채 Heartbeat 주기가 지나면 Heartbeat를 보낸다
// - 비상정지는 EStop을 바로 한 번 보내고, 잃어버릴 것에 대비해 짧은 간격으로 몇 번 더 보낸다. EStop에는 Ack가 없으므로
//   그 뒤에도 State가 ESTOP을 알릴 때까지 Heartbeat 주기로 계속 보낸다. 그동안은 EStop만 보낸다
// - Reliable 명령(MoveTo, Command)은 cmd_id를 매겨 보내고, Ack가 올 때까지 다시 보낸다.
//   로봇 노드는 마지막 cmd_id 하나로 재전송을 가려내므로, 한 번에 하나씩 순서대로 보낸다
// - StreamSetpoint는 받는 대로 보낸다 (Ack가 없다). Heartbeat를 겸하므로 보내는 동안에는 Heartbeat가 나가지 않는다
// - 받은 데이터그램을 검사·디코딩해 State만 넘긴다. 정해 둔 시간 동안 State가 없으면 끊긴 것으로 본다
// - 로봇 노드는 마지막으로 받은 유효한 패킷의 출발 주소로 State·Ack를 보낸다고 가정한다 (프로토콜 미정).
//   그래서 소켓 하나로 보내고 받고, 로봇 노드 하나에 링크는 하나만 붙인다
// 시각은 부르는 쪽이 단조 시계로 준다.

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <utility>

#include "driver/node_packet.h"
#include "io/udp_socket.h"

struct NodeLinkConfig {
  uint32_t robotId = 0;  // Envelope.robot_id. 로봇 노드마다 다르다
  std::string host;      // 로봇 노드 IP (또는 이름)
  uint16_t port = 0;     // 로봇 노드가 받는 UDP 포트
  std::chrono::milliseconds heartbeatPeriod{0};
  std::chrono::milliseconds linkTimeout{0};
  std::chrono::milliseconds retryInterval{0};  // Reliable: Ack가 없으면 다시 보내는 간격
  int retryCount = 0;                          // Reliable: 다시 보내는 횟수 (처음 보낸 것은 세지 않는다)
};

// Reliable 명령 하나가 끝난 결과
struct ReliableResult {
  uint32_t cmdId = 0;
  // false: Ack를 받지 못했다. 다시 보내기를 다 했거나, 비상정지를 걸어서 그만 보냈거나 보내지 않았다 (result는 뜻이 없다)
  bool acked = false;
  dure::node::v1::AckResult result = dure::node::v1::ACK_RESULT_UNSPECIFIED;
};

class NodeLink {
 public:
  using Clock = std::chrono::steady_clock;

  explicit NodeLink(NodeLinkConfig config) : config_(std::move(config)) {}

  // 로봇 노드 주소로 UDP 소켓을 연다. 실패하면 error에 이유를 채우고 false
  bool begin(std::string& error);

  // 계속 부른다. 보낼 때가 된 것(EStop, Reliable 명령, Heartbeat)을 보낸다
  void update(Clock::time_point now);

  // 비상정지를 건다. EStop을 바로 한 번 보내고, 나머지는 update()가 보낸다: 짧은 간격으로 몇 번,
  // 그 뒤로는 로봇 노드가 State로 ESTOP을 알릴 때까지 Heartbeat 주기로. 끊겨 있던 로봇 노드도 다시 붙으면 걸린다.
  // 아직 끝나지 않은 Reliable 명령은 버린다 (결과는 acked = false). 해제는 Command(ESTOP_RELEASE)로만 한다
  void estop(Clock::time_point now);

  // 비상정지를 거는 중인가: EStop을 연달아 보내는 중이거나, 로봇 노드가 아직 ESTOP을 알리지 않았다.
  // 그동안은 EStop만 보내고 목표값과 Reliable 명령은 받지 않는다. 받으면 늦게 닿은 EStop이 ESTOP_RELEASE 뒤에
  // 다시 걸리거나, 다시 붙은 로봇 노드에 EStop보다 목표값이 먼저 닿을 수 있다
  bool estopPending() const { return estopRemaining_ > 0 || !estopConfirmed_; }

  // 연속 목표값(StreamSetpoint)을 바로 보낸다. 관절 수가 프로토콜의 상한(kMaxJoints)을 넘거나
  // 비상정지를 거는 중이면 보내지 않고 false
  bool streamSetpoint(const float* targets, size_t count, uint32_t durationMs, Clock::time_point now);

  // Reliable 명령(Command, MoveTo)을 보낼 줄에 세우고, 매긴 cmd_id를 돌려준다. 보내는 일은 update()가 한다.
  // 결과는 Ack가 오거나 다시 보내기를 다 한 뒤 takeResult()로 나온다.
  // 비상정지를 거는 중이면 줄에 세우지 않고 바로 끝낸다 (결과는 acked = false).
  // MoveTo의 Ack는 움직이기 시작했다는 뜻이다. 그 뒤의 진행은 State의 cmd_id와 cmd_status로 본다.
  // count는 kMaxJoints 이하여야 한다
  uint32_t command(dure::node::v1::CommandKind kind);
  uint32_t moveTo(const float* targets, size_t count, uint32_t durationMs);

  // 끝난 Reliable 명령의 결과를 하나 꺼낸다. 없으면 false
  bool takeResult(ReliableResult& out);

  // 대기 중인 데이터그램을 읽어 State가 담긴 유효한 패킷 하나를 out에 채운다. Ack는 안에서 처리한다.
  // 무효한 데이터그램은 버리고 다음 것을 본다. 대기 중인 것이 없으면 false
  bool receive(Envelope& out, Clock::time_point now);

  // 마지막으로 State를 받은 지 linkTimeout이 지나지 않았나
  bool connected(Clock::time_point now) const;

  const NodeLinkConfig& config() const { return config_; }
  // 결과별 누적 데이터그램 수 (kOk = 유효한 패킷)
  uint32_t count(DecodeResult result) const { return counts_[size_t(result)]; }

 private:
  struct Reliable {
    uint32_t cmdId = 0;
    Envelope envelope;
  };

  void send(Envelope& envelope, Clock::time_point now);
  uint32_t takeCmdId();
  bool refuseReliable(uint32_t cmdId);
  void updateReliable(Clock::time_point now);
  void finishReliable(bool acked, dure::node::v1::AckResult result);

  NodeLinkConfig config_;
  UdpSocket socket_;
  uint32_t seq_ = 0;        // 보낸 패킷의 seq. 1부터 올린다
  int estopRemaining_ = 0;  // 짧은 간격으로 더 보낼 EStop 수
  bool estopConfirmed_ = true;  // 마지막으로 건 비상정지 뒤에 State가 ESTOP을 알렸다 (건 적이 없으면 true)
  uint32_t nextCmdId_ = 1;  // MoveTo와 Command가 함께 쓰는 번호 (0 = 없음)
  std::deque<Reliable> reliable_;      // 맨 앞이 지금 보내고 Ack를 기다리는 것
  int reliableSends_ = 0;              // 맨 앞 것을 보낸 횟수
  Clock::time_point reliableSentAt_;   // 맨 앞 것을 마지막으로 보낸 시각
  std::deque<ReliableResult> results_;  // 끝났지만 아직 꺼내 가지 않은 결과
  std::optional<Clock::time_point> lastSentAt_;
  std::optional<Clock::time_point> lastStateAt_;
  std::string packet_;                 // 보낼 데이터그램
  uint8_t buf_[kMaxDatagramSize + 1];  // +1: 최대 길이를 넘는 데이터그램을 알아보기 위함
  uint32_t counts_[size_t(DecodeResult::kCount)] = {};
};
