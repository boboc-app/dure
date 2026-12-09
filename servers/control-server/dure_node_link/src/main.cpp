// 노드 링크 ROS 노드. 로봇 노드 1개와의 링크(NodeLink)를 ROS 인터페이스로 내놓는다.
// 로봇 노드가 늘면 이 ROS 노드를 더 띄운다. 어느 로봇인지는 네임스페이스로, 어느 부위인지는
// ROS 노드 이름으로 준다 (예: 네임스페이스 /robot_1, 이름 arm).
//
//   ~/state      (dure_msgs/NodeState)  로봇 노드가 보낸 State. 받을 때마다 발행한다
//   ~/connected  (std_msgs/Bool)        링크 상태. 바뀔 때 발행하고, 늦게 구독해도 마지막 값을 받는다
//   estop        (std_msgs/Empty)       받으면 EStop을 보낸다. 로봇 단위라 한 로봇의 링크들이 함께 구독한다
//   ~/command    (dure_msgs/Command)    Command를 보내고, Ack가 오거나 다시 보내기를 다 한 뒤에 응답한다
//   ~/stream_setpoint (dure_msgs/Setpoint)  받는 대로 StreamSetpoint를 보낸다
//
// "~/"로 시작하는 이름은 이 ROS 노드의 것이고(/robot_1/arm/state), 나머지는 로봇의 것이다(/robot_1/estop).
// 소켓과 패킷 형식, 전송 규칙은 NodeLink가 맡는다 (main은 NodeLink만 안다).
// 파라미터와 앞으로 더할 인터페이스는 servers/control-server/README.md에 있다.

#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>

#include "dure_msgs/msg/node_state.hpp"
#include "dure_msgs/msg/setpoint.hpp"
#include "dure_msgs/srv/command.hpp"
#include "rclcpp/rclcpp.hpp"
#include "service/node_link.h"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"

namespace {

using dure_msgs::msg::NodeState;
using dure_msgs::msg::Setpoint;
using dure_msgs::srv::Command;
namespace pb = dure::node::v1;

// dure_msgs의 상수는 node.proto의 enum 값을 옮겨 적은 것이다. 어긋나면 여기서 빌드가 실패한다
static_assert(NodeState::SAFETY_STATE_UNSPECIFIED == pb::SAFETY_STATE_UNSPECIFIED);
static_assert(NodeState::SAFETY_STATE_IDLE == pb::SAFETY_STATE_IDLE);
static_assert(NodeState::SAFETY_STATE_ACTIVE == pb::SAFETY_STATE_ACTIVE);
static_assert(NodeState::SAFETY_STATE_TIMEOUT == pb::SAFETY_STATE_TIMEOUT);
static_assert(NodeState::SAFETY_STATE_ESTOP == pb::SAFETY_STATE_ESTOP);
static_assert(NodeState::SAFETY_STATE_FAULT == pb::SAFETY_STATE_FAULT);
static_assert(NodeState::CMD_STATUS_UNSPECIFIED == pb::CMD_STATUS_UNSPECIFIED);
static_assert(NodeState::CMD_STATUS_RUNNING == pb::CMD_STATUS_RUNNING);
static_assert(NodeState::CMD_STATUS_DONE == pb::CMD_STATUS_DONE);
static_assert(NodeState::CMD_STATUS_FAILED == pb::CMD_STATUS_FAILED);
static_assert(NodeState::CMD_STATUS_PREEMPTED == pb::CMD_STATUS_PREEMPTED);
static_assert(Command::Request::KIND_TORQUE_ON == pb::COMMAND_KIND_TORQUE_ON);
static_assert(Command::Request::KIND_TORQUE_OFF == pb::COMMAND_KIND_TORQUE_OFF);
static_assert(Command::Request::KIND_ESTOP_RELEASE == pb::COMMAND_KIND_ESTOP_RELEASE);
static_assert(Command::Response::RESULT_OK == pb::ACK_RESULT_OK);
static_assert(Command::Response::RESULT_REJECTED == pb::ACK_RESULT_REJECTED);
static_assert(Command::Response::RESULT_INVALID == pb::ACK_RESULT_INVALID);

constexpr auto kTickPeriod = std::chrono::milliseconds(5);        // 소켓을 읽고 보낼 것을 보내는 주기
constexpr auto kDropReportPeriod = std::chrono::milliseconds(1000);  // 버린 데이터그램을 알리는 주기

// 파라미터를 읽는다. 틀린 값이면 이유를 담아 던진다
NodeLinkConfig readConfig(rclcpp::Node& node) {
  const int64_t robotId = node.declare_parameter<int64_t>("robot_id", 0);
  const std::string host = node.declare_parameter<std::string>("host", "");
  const int64_t port = node.declare_parameter<int64_t>("port", 47000);  // 임시값
  const int64_t heartbeatPeriodMs = node.declare_parameter<int64_t>("heartbeat_period_ms", 100);  // 임시값
  const int64_t linkTimeoutMs = node.declare_parameter<int64_t>("link_timeout_ms", 500);          // 임시값
  const int64_t retryIntervalMs = node.declare_parameter<int64_t>("retry_interval_ms", 50);       // 임시값
  const int64_t retryCount = node.declare_parameter<int64_t>("retry_count", 10);                  // 임시값

  // 0은 proto3에서 "값 없음"과 구분되지 않아 쓰지 않는다 (로봇 노드도 0을 받지 않는다)
  if (robotId < 1 || robotId > UINT32_MAX) throw std::invalid_argument("파라미터 robot_id: 1 이상의 정수가 필요하다");
  if (host.empty()) throw std::invalid_argument("파라미터 host: 로봇 노드의 IP가 필요하다");
  if (port < 1 || port > 65535) throw std::invalid_argument("파라미터 port: 1~65535 정수가 필요하다");
  if (heartbeatPeriodMs < 1) throw std::invalid_argument("파라미터 heartbeat_period_ms: 1 이상이어야 한다");
  if (linkTimeoutMs < 1) throw std::invalid_argument("파라미터 link_timeout_ms: 1 이상이어야 한다");
  if (retryIntervalMs < 1) throw std::invalid_argument("파라미터 retry_interval_ms: 1 이상이어야 한다");
  if (retryCount < 0 || retryCount > 1000) throw std::invalid_argument("파라미터 retry_count: 0~1000이어야 한다");

  NodeLinkConfig config;
  config.robotId = uint32_t(robotId);
  config.host = host;
  config.port = uint16_t(port);
  config.heartbeatPeriod = std::chrono::milliseconds(heartbeatPeriodMs);
  config.linkTimeout = std::chrono::milliseconds(linkTimeoutMs);
  config.retryInterval = std::chrono::milliseconds(retryIntervalMs);
  config.retryCount = int(retryCount);
  return config;
}

class NodeLinkNode : public rclcpp::Node {
 public:
  NodeLinkNode() : Node("node_link"), link_(readConfig(*this)) {
    std::string error;
    if (!link_.begin(error)) throw std::runtime_error(error);

    statePublisher_ = create_publisher<NodeState>("~/state", rclcpp::QoS(10));
    // 늦게 구독한 쪽도 지금 상태를 알 수 있게 마지막 값을 남겨 둔다
    connectedPublisher_ = create_publisher<std_msgs::msg::Bool>("~/connected", rclcpp::QoS(1).transient_local());
    publishConnected(false);
    estopSubscription_ = create_subscription<std_msgs::msg::Empty>(
        "estop", rclcpp::QoS(10), [this](const std_msgs::msg::Empty&) { onEstop(); });
    // 밀렸으면 마지막 목표값만 쓴다. 발행하는 쪽의 QoS가 어느 쪽이든 받도록 best effort로 구독한다
    setpointSubscription_ = create_subscription<Setpoint>(
        "~/stream_setpoint", rclcpp::QoS(1).best_effort(), [this](const Setpoint& setpoint) { onSetpoint(setpoint); });
    // 응답은 Ack를 받은 뒤 tick()에서 한다. 콜백에서 기다리면 그동안 Heartbeat와 수신이 멈춘다
    commandService_ = create_service<Command>(
        "~/command", [this](std::shared_ptr<rmw_request_id_t> requestId, std::shared_ptr<Command::Request> request) {
          onCommand(*requestId, *request);
        });

    const NodeLinkConfig& config = link_.config();
    RCLCPP_INFO(get_logger(), "robot_id=%u, 로봇 노드 %s:%u", config.robotId, config.host.c_str(), config.port);

    tickTimer_ = create_wall_timer(kTickPeriod, [this] { tick(); });
    dropReportTimer_ = create_wall_timer(kDropReportPeriod, [this] { reportDrops(); });
  }

 private:
  // 보낼 것을 보내고, 받은 State를 모두 발행하고, 끝난 명령에 응답하고, 링크 상태가 바뀌었으면 알린다
  void tick() {
    const auto now = NodeLink::Clock::now();
    link_.update(now);

    Envelope envelope;
    while (link_.receive(envelope, now)) publishState(envelope);

    ReliableResult result;
    while (link_.takeResult(result)) respondCommand(result);

    const bool connected = link_.connected(now);
    if (connected == connected_) return;
    if (connected) {
      RCLCPP_INFO(get_logger(), "로봇 노드와 연결됐다 (State 수신)");
    } else {
      RCLCPP_WARN(get_logger(), "로봇 노드와 끊겼다 (%lld ms 동안 State가 없다)",
                  static_cast<long long>(link_.config().linkTimeout.count()));
    }
    publishConnected(connected);
  }

  // 타이머를 기다리지 않고 바로 보낸다. 남은 횟수는 tick()이 보낸다
  void onEstop() {
    const auto now = NodeLink::Clock::now();
    link_.estop(now);
    RCLCPP_WARN(get_logger(), "비상정지: EStop을 보낸다%s",
                link_.connected(now) ? "" : " (로봇 노드와 끊겨 있어 닿지 않을 수 있다)");
  }

  // 타이머를 기다리지 않고 바로 보낸다. 값이 맞는지는 로봇 노드가 판단한다 (틀리면 무시한다)
  void onSetpoint(const Setpoint& setpoint) {
    if (setpoint.targets.size() > kMaxJoints) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "stream_setpoint: 관절이 %zu개다. %zu개까지 보낼 수 있다",
                           setpoint.targets.size(), kMaxJoints);
      return;
    }
    link_.streamSetpoint(setpoint.targets.data(), setpoint.targets.size(), setpoint.duration_ms,
                         NodeLink::Clock::now());
  }

  // 링크의 줄에 세우고, 응답할 곳을 cmd_id로 기억해 둔다. kind가 맞는지는 로봇 노드가 판단한다 (INVALID)
  void onCommand(const rmw_request_id_t& requestId, const Command::Request& request) {
    const uint32_t cmdId = link_.command(static_cast<pb::CommandKind>(request.kind));
    pendingCommands_[cmdId] = PendingCommand{requestId, request.kind};
  }

  void respondCommand(const ReliableResult& result) {
    const auto found = pendingCommands_.find(result.cmdId);
    if (found == pendingCommands_.end()) return;
    PendingCommand& pending = found->second;

    Command::Response response;
    response.acked = result.acked;
    response.result = uint8_t(result.result);
    commandService_->send_response(pending.requestId, response);

    const std::string kind = pb::CommandKind_Name(pb::CommandKind(pending.kind));
    if (result.acked) {
      RCLCPP_INFO(get_logger(), "Command %s(%u): %s", kind.c_str(), pending.kind,
                  pb::AckResult_Name(result.result).c_str());
    } else {
      RCLCPP_WARN(get_logger(), "Command %s(%u): Ack를 받지 못했다", kind.c_str(), pending.kind);
    }
    pendingCommands_.erase(found);
  }

  void publishState(const Envelope& envelope) {
    const pb::State& state = envelope.state();
    NodeState message;
    message.header.stamp = now();
    message.robot_id = envelope.robot_id();
    message.node_timestamp_us = envelope.timestamp_us();
    message.safety_state = uint8_t(state.safety_state());
    message.cmd_id = state.cmd_id();
    message.cmd_status = uint8_t(state.cmd_status());
    message.positions.assign(state.positions().begin(), state.positions().end());
    message.loads.assign(state.loads().begin(), state.loads().end());
    message.temps_c.assign(state.temps_c().begin(), state.temps_c().end());
    message.servo_errors.assign(state.servo_errors().begin(), state.servo_errors().end());
    statePublisher_->publish(message);
  }

  void publishConnected(bool connected) {
    connected_ = connected;
    std_msgs::msg::Bool message;
    message.data = connected;
    connectedPublisher_->publish(message);
  }

  // 버린 데이터그램이 늘었으면 사유별 누적 수를 한 줄로 알린다
  void reportDrops() {
    uint32_t dropped = 0;
    std::string counts;
    for (size_t i = 0; i < size_t(DecodeResult::kCount); ++i) {
      const DecodeResult result = DecodeResult(i);
      if (result != DecodeResult::kOk) dropped += link_.count(result);
      counts += std::string(" ") + decodeResultName(result) + "=" + std::to_string(link_.count(result));
    }
    if (dropped == reportedDrops_) return;
    reportedDrops_ = dropped;
    RCLCPP_WARN(get_logger(), "버린 데이터그램이 있다. 수신 누적%s", counts.c_str());
  }

  struct PendingCommand {
    rmw_request_id_t requestId;
    uint8_t kind = 0;
  };

  NodeLink link_;
  bool connected_ = false;
  uint32_t reportedDrops_ = 0;
  std::map<uint32_t, PendingCommand> pendingCommands_;  // cmd_id → 아직 응답하지 않은 command 요청
  rclcpp::Publisher<NodeState>::SharedPtr statePublisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr connectedPublisher_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr estopSubscription_;
  rclcpp::Subscription<Setpoint>::SharedPtr setpointSubscription_;
  rclcpp::Service<Command>::SharedPtr commandService_;
  rclcpp::TimerBase::SharedPtr tickTimer_;
  rclcpp::TimerBase::SharedPtr dropReportTimer_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  std::shared_ptr<NodeLinkNode> node;
  try {
    node = std::make_shared<NodeLinkNode>();
  } catch (const std::exception& e) {  // 파라미터가 틀렸거나 소켓을 열지 못했다
    RCLCPP_FATAL(rclcpp::get_logger("node_link"), "시작하지 못했다: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
