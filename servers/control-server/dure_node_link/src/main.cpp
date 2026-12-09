// 노드 링크 ROS 노드. 로봇 노드 1개와의 링크(NodeLink)를 ROS 인터페이스로 내놓는다.
// 로봇 노드가 늘면 이 ROS 노드를 더 띄운다. 어느 로봇인지는 네임스페이스로, 어느 부위인지는
// ROS 노드 이름으로 준다 (예: 네임스페이스 /robot_1, 이름 arm).
//
//   ~/state      (dure_msgs/NodeState)  로봇 노드가 보낸 State. 받을 때마다 발행한다
//   ~/connected  (std_msgs/Bool)        링크 상태. 바뀔 때 발행하고, 늦게 구독해도 마지막 값을 받는다
//   estop        (std_msgs/Empty)       받으면 로봇 노드가 ESTOP을 알릴 때까지 EStop을 보낸다.
//                                       로봇 단위라 한 로봇의 링크들이 함께 구독한다
//   ~/command    (dure_msgs/Command)    Command를 보내고, Ack가 오거나 다시 보내기를 다 한 뒤에 응답한다
//   ~/stream_setpoint (dure_msgs/Setpoint)  받는 대로 StreamSetpoint를 보낸다
//   ~/move_to    (dure_msgs/MoveTo 액션) MoveTo를 보내고, State가 알려 오는 진행을 따라가 결과를 정한다
//   joint_states (sensor_msgs/JointState) State의 위치에 관절 이름을 붙여 낸다. 로봇 단위이고,
//                                         joint_names 파라미터를 받았을 때만 낸다
//
// "~/"로 시작하는 이름은 이 ROS 노드의 것이고(/robot_1/arm/state), 나머지는 로봇의 것이다(/robot_1/estop).
// 소켓과 패킷 형식, 전송 규칙은 NodeLink가 맡는다 (main은 NodeLink만 안다).
// 파라미터는 servers/control-server/README.md에 있다.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "dure_msgs/action/move_to.hpp"
#include "dure_msgs/msg/node_state.hpp"
#include "dure_msgs/msg/setpoint.hpp"
#include "dure_msgs/srv/command.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "service/node_link.h"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"

namespace {

using dure_msgs::msg::NodeState;
using dure_msgs::msg::Setpoint;
using dure_msgs::srv::Command;
using dure_msgs::action::MoveTo;
using sensor_msgs::msg::JointState;
using MoveToHandle = rclcpp_action::ServerGoalHandle<MoveTo>;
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

const char* outcomeName(uint8_t outcome) {
  switch (outcome) {
    case MoveTo::Result::OUTCOME_ARRIVED: return "ARRIVED";
    case MoveTo::Result::OUTCOME_REJECTED: return "REJECTED";
    case MoveTo::Result::OUTCOME_INVALID: return "INVALID";
    case MoveTo::Result::OUTCOME_NO_ACK: return "NO_ACK";
    case MoveTo::Result::OUTCOME_FAILED: return "FAILED";
    case MoveTo::Result::OUTCOME_PREEMPTED: return "PREEMPTED";
    case MoveTo::Result::OUTCOME_NOT_REACHED: return "NOT_REACHED";
    case MoveTo::Result::OUTCOME_LOST: return "LOST";
    default: return "?";
  }
}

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

// 관절 이름 목록을 읽는다. 비어 있으면 joint_states를 내지 않는다는 뜻이다
std::vector<std::string> readJointNames(rclcpp::Node& node) {
  const auto names = node.declare_parameter<std::vector<std::string>>("joint_names", std::vector<std::string>{});
  if (names.size() > kMaxJoints) {
    throw std::invalid_argument("파라미터 joint_names: 관절은 " + std::to_string(kMaxJoints) + "개까지다");
  }
  std::set<std::string> seen;
  for (const std::string& name : names) {
    if (name.empty()) throw std::invalid_argument("파라미터 joint_names: 빈 이름이 있다");
    if (!seen.insert(name).second) throw std::invalid_argument("파라미터 joint_names: 이름이 겹친다 (" + name + ")");
  }
  return names;
}

class NodeLinkNode : public rclcpp::Node {
 public:
  NodeLinkNode() : Node("node_link"), link_(readConfig(*this)) {
    // 도달 판정: 로봇 노드가 DONE을 알린 뒤 이 시간 안에 모든 관절이 허용 오차 안에 들어와야 한다 (임시값)
    reachTolerance_ = declare_parameter<double>("reach_tolerance_rad", 0.05);
    const int64_t reachSettleMs = declare_parameter<int64_t>("reach_settle_ms", 500);
    if (!(reachTolerance_ > 0)) throw std::invalid_argument("파라미터 reach_tolerance_rad: 0보다 커야 한다");
    if (reachSettleMs < 0) throw std::invalid_argument("파라미터 reach_settle_ms: 0 이상이어야 한다");
    reachSettle_ = std::chrono::milliseconds(reachSettleMs);
    // 관절 이름은 로봇 종류의 것이라 그 종류의 ROS 패키지가 준다 (순서는 State의 배열과 같다)
    jointNames_ = readJointNames(*this);

    std::string error;
    if (!link_.begin(error)) throw std::runtime_error(error);

    statePublisher_ = create_publisher<NodeState>("~/state", rclcpp::QoS(10));
    // 늦게 구독한 쪽도 지금 상태를 알 수 있게 마지막 값을 남겨 둔다
    connectedPublisher_ = create_publisher<std_msgs::msg::Bool>("~/connected", rclcpp::QoS(1).transient_local());
    publishConnected(false);
    // 로봇 단위 토픽이다. 한 로봇의 링크들이 저마다 자기 관절만 담아 같은 토픽에 낸다
    if (!jointNames_.empty()) jointStatePublisher_ = create_publisher<JointState>("joint_states", rclcpp::QoS(10));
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
    moveToServer_ = rclcpp_action::create_server<MoveTo>(
        this, "~/move_to",
        [this](const rclcpp_action::GoalUUID&, std::shared_ptr<const MoveTo::Goal> goal) { return onMoveToGoal(*goal); },
        // 프로토콜에 정지 명령이 없어 취소는 받지 않는다
        [](std::shared_ptr<MoveToHandle>) { return rclcpp_action::CancelResponse::REJECT; },
        [this](std::shared_ptr<MoveToHandle> handle) { startMoveTo(std::move(handle)); });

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
    while (link_.receive(envelope, now)) {
      const rclcpp::Time stamp = this->now();  // 받은 시각. 로봇 노드의 시계는 제어 서버와 맞춰져 있지 않다
      publishState(envelope, stamp);
      publishJointState(envelope.state(), stamp);
      if (moveTo_ && moveTo_->acked) trackMoveTo(envelope.state(), now);
    }

    ReliableResult result;
    while (link_.takeResult(result)) {
      if (moveTo_ && result.cmdId == moveTo_->cmdId) {
        onMoveToAck(result, now);
      } else {
        respondCommand(result);
      }
    }

    reportEstop(now);

    const bool connected = link_.connected(now);
    if (connected == connected_) return;
    if (connected) {
      RCLCPP_INFO(get_logger(), "로봇 노드와 연결됐다 (State 수신)");
    } else {
      RCLCPP_WARN(get_logger(), "로봇 노드와 끊겼다 (%lld ms 동안 State가 없다)",
                  static_cast<long long>(link_.config().linkTimeout.count()));
      // 움직이기 시작한 MoveTo의 끝을 볼 수 없게 됐다 (Ack 전이면 링크가 NO_ACK로 끝낸다)
      if (moveTo_ && moveTo_->acked) finishMoveTo(MoveTo::Result::OUTCOME_LOST);
    }
    publishConnected(connected);
  }

  // 타이머를 기다리지 않고 바로 보낸다. 나머지는 tick()이 로봇 노드가 ESTOP을 알릴 때까지 보낸다
  void onEstop() {
    const auto now = NodeLink::Clock::now();
    if (!link_.estopPending()) estopAt_ = now;
    link_.estop(now);
    RCLCPP_WARN(get_logger(), "비상정지: EStop을 보낸다%s",
                link_.connected(now) ? "" : " (로봇 노드와 끊겨 있다. 다시 붙으면 걸린다)");
  }

  // 비상정지가 걸렸는지 알린다. 걸리지 않은 채 시간이 지나면 계속 보내는 중임을 알린다
  void reportEstop(NodeLink::Clock::time_point now) {
    const bool pending = link_.estopPending();
    if (estopPending_ && !pending) RCLCPP_INFO(get_logger(), "비상정지가 걸렸다 (로봇 노드가 ESTOP을 알렸다)");
    estopPending_ = pending;
    if (pending && now - estopAt_ > link_.config().linkTimeout) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "로봇 노드가 ESTOP을 알리지 않는다. 알릴 때까지 EStop을 계속 보내고, 다른 명령은 받지 않는다");
    }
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
    if (link_.estopPending()) RCLCPP_WARN(get_logger(), "command: 비상정지를 거는 중이라 보내지 않는다");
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

  // 관절 수가 프로토콜의 상한 안이면 받는다. 그 로봇 노드에 맞는 값인지는 로봇 노드가 판단한다 (INVALID)
  rclcpp_action::GoalResponse onMoveToGoal(const MoveTo::Goal& goal) {
    if (goal.targets.empty() || goal.targets.size() > kMaxJoints) {
      RCLCPP_WARN(get_logger(), "move_to: 관절이 %zu개다. 1~%zu개여야 한다", goal.targets.size(), kMaxJoints);
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  // 진행 중이던 목표는 새 목표가 대체한다 (로봇 노드의 규칙과 같다)
  void startMoveTo(std::shared_ptr<MoveToHandle> handle) {
    if (moveTo_) finishMoveTo(MoveTo::Result::OUTCOME_PREEMPTED);
    if (link_.estopPending()) RCLCPP_WARN(get_logger(), "move_to: 비상정지를 거는 중이라 보내지 않는다");
    const MoveTo::Goal& goal = *handle->get_goal();
    ActiveMoveTo moveTo;
    moveTo.cmdId = link_.moveTo(goal.targets.data(), goal.targets.size(), goal.duration_ms);
    moveTo.handle = std::move(handle);
    moveTo_ = std::move(moveTo);
  }

  // Ack가 OK면 로봇 노드가 움직이기 시작했다. 그 뒤는 State를 보고 따라간다 (trackMoveTo)
  void onMoveToAck(const ReliableResult& result, NodeLink::Clock::time_point now) {
    if (!result.acked) return finishMoveTo(MoveTo::Result::OUTCOME_NO_ACK);
    if (result.result == pb::ACK_RESULT_REJECTED) return finishMoveTo(MoveTo::Result::OUTCOME_REJECTED);
    if (result.result != pb::ACK_RESULT_OK) return finishMoveTo(MoveTo::Result::OUTCOME_INVALID);
    moveTo_->acked = true;
    moveTo_->ackedAt = now;
  }

  // State 하나를 보고 MoveTo의 진행을 따라간다. 끝났으면 결과를 정한다
  void trackMoveTo(const pb::State& state, NodeLink::Clock::time_point now) {
    ActiveMoveTo& moveTo = *moveTo_;
    if (state.cmd_id() != moveTo.cmdId) {
      // 로봇 노드가 이 명령을 추적하지 않는다. Ack보다 먼저 보낸 State일 수 있어, 한 번도 보지 못했으면 잠시 기다린다
      if (!moveTo.seen && now - moveTo.ackedAt < link_.config().linkTimeout) return;
      // 다른 번호면 다른 MoveTo가 대체한 것이고, 0이면 로봇 노드가 잊었다 (다시 시작했다)
      return finishMoveTo(state.cmd_id() != 0 ? MoveTo::Result::OUTCOME_PREEMPTED : MoveTo::Result::OUTCOME_LOST);
    }
    moveTo.seen = true;

    switch (state.cmd_status()) {
      case pb::CMD_STATUS_FAILED:
        return finishMoveTo(MoveTo::Result::OUTCOME_FAILED);
      case pb::CMD_STATUS_PREEMPTED:
        return finishMoveTo(MoveTo::Result::OUTCOME_PREEMPTED);
      case pb::CMD_STATUS_DONE:
        // 도달했는지는 제어 서버가 판단한다. 서보가 뒤따라오는 시간을 조금 준다
        if (reached(state, *moveTo.handle->get_goal())) return finishMoveTo(MoveTo::Result::OUTCOME_ARRIVED);
        if (!moveTo.doneAt) moveTo.doneAt = now;
        if (now - *moveTo.doneAt >= reachSettle_) return finishMoveTo(MoveTo::Result::OUTCOME_NOT_REACHED);
        break;
      default:
        break;
    }

    auto feedback = std::make_shared<MoveTo::Feedback>();
    feedback->positions = lastPositions_;
    moveTo.handle->publish_feedback(feedback);
  }

  bool reached(const pb::State& state, const MoveTo::Goal& goal) const {
    if (size_t(state.positions_size()) != goal.targets.size()) return false;
    for (size_t i = 0; i < goal.targets.size(); ++i) {
      if (!(std::fabs(state.positions(int(i)) - goal.targets[i]) <= reachTolerance_)) return false;
    }
    return true;
  }

  void finishMoveTo(uint8_t outcome) {
    auto result = std::make_shared<MoveTo::Result>();
    result->outcome = outcome;
    result->positions = lastPositions_;
    if (outcome == MoveTo::Result::OUTCOME_ARRIVED) {
      RCLCPP_INFO(get_logger(), "MoveTo(cmd_id=%u): %s", moveTo_->cmdId, outcomeName(outcome));
      moveTo_->handle->succeed(result);
    } else {
      RCLCPP_WARN(get_logger(), "MoveTo(cmd_id=%u): %s", moveTo_->cmdId, outcomeName(outcome));
      moveTo_->handle->abort(result);
    }
    moveTo_.reset();
  }

  void publishState(const Envelope& envelope, const rclcpp::Time& stamp) {
    const pb::State& state = envelope.state();
    lastPositions_.assign(state.positions().begin(), state.positions().end());
    NodeState message;
    message.header.stamp = stamp;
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

  // 관절 이름의 수와 State의 관절 수가 같을 때만 낸다. 어긋난 채로 내면 엉뚱한 관절의 위치가 된다
  void publishJointState(const pb::State& state, const rclcpp::Time& stamp) {
    if (!jointStatePublisher_) return;
    if (size_t(state.positions_size()) != jointNames_.size()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "joint_states를 내지 않는다: joint_names는 %zu개인데 State의 관절은 %d개다",
                           jointNames_.size(), state.positions_size());
      return;
    }
    JointState message;
    message.header.stamp = stamp;
    message.name = jointNames_;
    message.position.assign(state.positions().begin(), state.positions().end());
    jointStatePublisher_->publish(message);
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

  // 진행 중인 move_to 목표. 한 번에 하나다
  struct ActiveMoveTo {
    std::shared_ptr<MoveToHandle> handle;
    uint32_t cmdId = 0;
    bool acked = false;  // Ack OK를 받았다 (로봇 노드가 움직이기 시작했다)
    bool seen = false;   // State에서 이 cmd_id를 본 적이 있다
    NodeLink::Clock::time_point ackedAt;
    std::optional<NodeLink::Clock::time_point> doneAt;  // 처음 DONE을 본 시각
  };

  NodeLink link_;
  bool connected_ = false;
  bool estopPending_ = false;            // 지난 tick에서 비상정지를 거는 중이었나
  NodeLink::Clock::time_point estopAt_;  // 지금 거는 비상정지를 처음 받은 시각
  uint32_t reportedDrops_ = 0;
  double reachTolerance_ = 0;
  std::chrono::milliseconds reachSettle_{0};
  std::vector<std::string> jointNames_;                 // 비어 있으면 joint_states를 내지 않는다
  std::vector<float> lastPositions_;                    // 마지막으로 받은 State의 위치
  std::map<uint32_t, PendingCommand> pendingCommands_;  // cmd_id → 아직 응답하지 않은 command 요청
  std::optional<ActiveMoveTo> moveTo_;
  rclcpp::Publisher<NodeState>::SharedPtr statePublisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr connectedPublisher_;
  rclcpp::Publisher<JointState>::SharedPtr jointStatePublisher_;  // joint_names가 없으면 만들지 않는다
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr estopSubscription_;
  rclcpp::Subscription<Setpoint>::SharedPtr setpointSubscription_;
  rclcpp::Service<Command>::SharedPtr commandService_;
  rclcpp_action::Server<MoveTo>::SharedPtr moveToServer_;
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
