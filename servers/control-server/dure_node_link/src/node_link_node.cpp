// 제어 서버의 노드 링크 ROS 2 노드 (로봇 종류와 무관)
//
// 파라미터로 받은 로봇마다:
//   - 하트비트를 주기적으로 보내 링크를 유지한다
//   - State를 받아 robot_<id>/state (dure_msgs/RobotState)로 발행한다
//   - robot_<id>/estop 또는 estop_all (std_msgs/Empty)을 받으면 노드에 EStop을 보낸다
//
// TODO: MoveTo·Command(Reliable)와 StreamSetpoint 경로, 관제 서버(MQTT) 연동

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "dure_msgs/msg/robot_state.hpp"
#include "dure_node_link/node_link.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/empty.hpp"

using namespace std::chrono_literals;
using dure::node_link::NodeLink;
using RobotStateMsg = dure_msgs::msg::RobotState;

class NodeLinkNode : public rclcpp::Node {
 public:
  NodeLinkNode() : Node("node_link") {
    const auto ids = declare_parameter<std::vector<int64_t>>("robot_ids", std::vector<int64_t>{});
    const auto hosts = declare_parameter<std::vector<std::string>>("hosts", std::vector<std::string>{});
    const auto ports = declare_parameter<std::vector<int64_t>>("ports", std::vector<int64_t>{});
    const auto heartbeat_ms = declare_parameter<int64_t>("heartbeat_period_ms", 100);
    link_timeout_ = std::chrono::milliseconds(declare_parameter<int64_t>("link_timeout_ms", 500));

    if (ids.size() != hosts.size() || ids.size() != ports.size()) {
      throw std::invalid_argument("robot_ids, hosts, ports 길이가 같아야 합니다");
    }
    if (ids.empty()) RCLCPP_WARN(get_logger(), "robot_ids가 비어 있습니다");

    for (size_t i = 0; i < ids.size(); ++i) {
      auto robot = std::make_unique<Robot>();
      robot->link = std::make_unique<NodeLink>(static_cast<uint32_t>(ids[i]), hosts[i],
                                               static_cast<uint16_t>(ports[i]));
      std::string error;
      if (!robot->link->open(&error)) {
        throw std::runtime_error("robot " + std::to_string(ids[i]) + ": " + error);
      }
      const std::string ns = "robot_" + std::to_string(ids[i]);
      robot->state_pub = create_publisher<RobotStateMsg>(ns + "/state", rclcpp::SensorDataQoS());
      NodeLink* link = robot->link.get();
      robot->estop_sub = create_subscription<std_msgs::msg::Empty>(
          ns + "/estop", rclcpp::QoS(10).reliable(), [this, link](std_msgs::msg::Empty::ConstSharedPtr) {
            RCLCPP_WARN(get_logger(), "EStop → robot %u", link->robotId());
            link->sendEStop();
          });
      RCLCPP_INFO(get_logger(), "robot %ld → %s:%ld", ids[i], hosts[i].c_str(), ports[i]);
      robots_.push_back(std::move(robot));
    }

    estop_all_sub_ = create_subscription<std_msgs::msg::Empty>(
        "estop_all", rclcpp::QoS(10).reliable(), [this](std_msgs::msg::Empty::ConstSharedPtr) {
          RCLCPP_WARN(get_logger(), "EStop → all robots");
          for (auto& r : robots_) r->link->sendEStop();
        });

    heartbeat_timer_ = create_wall_timer(std::chrono::milliseconds(heartbeat_ms), [this] {
      for (auto& r : robots_) r->link->sendHeartbeat();
      reportLinkChanges();
    });
    poll_timer_ = create_wall_timer(5ms, [this] { pollAll(); });
  }

 private:
  struct Robot {
    std::unique_ptr<NodeLink> link;
    rclcpp::Publisher<RobotStateMsg>::SharedPtr state_pub;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr estop_sub;
    bool was_alive = false;
  };

  void pollAll() {
    for (auto& r : robots_) {
      r->link->poll([&](const dure::node::v1::State& s, uint64_t node_ts_us) {
        RobotStateMsg msg;
        msg.header.stamp = now();
        msg.robot_id = r->link->robotId();
        msg.node_timestamp_us = node_ts_us;
        msg.link_alive = true;
        msg.safety_state = static_cast<uint8_t>(s.safety_state());
        msg.cmd_id = s.cmd_id();
        msg.cmd_status = static_cast<uint8_t>(s.cmd_status());
        msg.positions.assign(s.positions().begin(), s.positions().end());
        msg.loads.assign(s.loads().begin(), s.loads().end());
        msg.temps_c.assign(s.temps_c().begin(), s.temps_c().end());
        msg.servo_errors.assign(s.servo_errors().begin(), s.servo_errors().end());
        r->state_pub->publish(msg);
      });
    }
  }

  void reportLinkChanges() {
    const auto t = NodeLink::Clock::now();
    for (auto& r : robots_) {
      const bool alive = r->link->alive(t, link_timeout_);
      if (alive != r->was_alive) {
        if (alive) {
          RCLCPP_INFO(get_logger(), "robot %u link up", r->link->robotId());
        } else {
          RCLCPP_WARN(get_logger(), "robot %u link down", r->link->robotId());
          RobotStateMsg msg;  // 끊김을 구독자에게도 알린다
          msg.header.stamp = now();
          msg.robot_id = r->link->robotId();
          msg.link_alive = false;
          r->state_pub->publish(msg);
        }
        r->was_alive = alive;
      }
    }
  }

  std::vector<std::unique_ptr<Robot>> robots_;
  std::chrono::milliseconds link_timeout_{500};
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr estop_all_sub_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp::TimerBase::SharedPtr poll_timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NodeLinkNode>());
  rclcpp::shutdown();
  return 0;
}
