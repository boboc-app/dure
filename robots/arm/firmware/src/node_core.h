#pragma once
// 로봇 노드 동작 로직 (하드웨어·네트워크와 분리)
//
// tools/dure_tools/virtual_robot/node.py 와 같은 규칙을 따른다. 한쪽을 고치면 다른 쪽도 고친다.
// 규칙의 출처: protocol/node-udp/README.md ("노드 동작 규칙", "스켈레톤에서 임시로 정한 것")
//
// 로봇팔 한 종류로 끝까지 만든 뒤 두 번째 종류를 붙일 때 robots/common 으로 옮길 후보.

#include <cstddef>
#include <cstdint>

#include "node.pb.h"

namespace dure {

constexpr size_t kMaxJoints = 8;  // node.options의 max_count와 같음
constexpr size_t kAckMemory = 8;  // 기억해 두는 최근 Ack 수

struct JointSpec {
  const char* name;
  uint8_t servo_id;
  float min_rad;
  float max_rad;
  float max_vel_rad_s;

  float clamp(float v) const { return v < min_rad ? min_rad : (v > max_rad ? max_rad : v); }
};

// 시작 위치 → 목표를 정해진 시간에 선형 보간. 전 관절이 함께 도착한다.
class Interpolator {
 public:
  void retarget(const float* start, const float* goal, size_t n, uint64_t duration_us, uint64_t now_us);
  void hold(const float* current, size_t n, uint64_t now_us);
  void sample(uint64_t now_us, float* out) const;
  bool done(uint64_t now_us) const { return now_us - t0_us_ >= duration_us_; }

 private:
  size_t n_ = 0;
  float start_[kMaxJoints] = {};
  float goal_[kMaxJoints] = {};
  uint64_t t0_us_ = 0;
  uint64_t duration_us_ = 0;
};

class NodeCore {
 public:
  NodeCore(uint32_t robot_id, const JointSpec* joints, size_t n, uint32_t command_timeout_ms);

  // 링크
  bool accepts(const dure_node_v1_Envelope& env) const;
  void resetLink();  // 송신 측(피어)이 바뀌면 호출 (임시 규칙)
  // 수신한 봉투를 처리한다. 바로 보낼 응답(Ack)이 있으면 reply를 채우고 true.
  bool handle(const dure_node_v1_Envelope& env, uint64_t now_us, dure_node_v1_Envelope* reply);

  // 주기 처리: 타임아웃 확인과 보간 진행
  void tick(uint64_t now_us);
  void fault(uint64_t now_us);  // 서보 과부하·과열 감지 시 호출

  // 서보 계층과 주고받는 값
  void setMeasured(const float* positions);  // 서보에서 읽은 실제 위치 [rad]
  const float* measured() const { return measured_; }
  const float* setpoint() const { return setpoint_; }  // 서보에 보낼 목표 위치 [rad]
  bool torqueEnabled() const { return torque_; }

  size_t jointCount() const { return n_; }
  dure_node_v1_SafetyState safety() const { return safety_; }
  uint32_t cmdId() const { return cmd_id_; }
  dure_node_v1_CmdStatus cmdStatus() const { return cmd_status_; }

  // State 봉투를 채운다. positions는 measured, 서보 피드백(loads 등)은 호출 측이 채운다.
  void makeState(uint64_t now_us, dure_node_v1_Envelope* out);

 private:
  void advance(uint64_t now_us);
  void stopMotion(uint64_t now_us);
  void enterEStop(uint64_t now_us);
  bool validTargets(const float* targets, pb_size_t count) const;
  void retarget(const float* targets, uint32_t duration_ms, uint64_t now_us);
  void onStreamSetpoint(const dure_node_v1_StreamSetpoint& sp, uint64_t now_us);
  dure_node_v1_AckResult onMoveTo(const dure_node_v1_MoveTo& m, uint64_t now_us);
  dure_node_v1_AckResult onCommand(const dure_node_v1_Command& c, uint64_t now_us);
  bool reliable(uint32_t cmd_id, const dure_node_v1_Envelope& env, uint64_t now_us,
                dure_node_v1_Envelope* reply);
  void initEnvelope(uint64_t now_us, dure_node_v1_Envelope* out);
  void makeAck(uint32_t cmd_id, dure_node_v1_AckResult result, uint64_t now_us, dure_node_v1_Envelope* out);

  const uint32_t robot_id_;
  const JointSpec* const joints_;
  const size_t n_;
  const uint64_t timeout_us_;

  float measured_[kMaxJoints] = {};
  float setpoint_[kMaxJoints] = {};
  Interpolator interp_;

  dure_node_v1_SafetyState safety_ = dure_node_v1_SafetyState_SAFETY_STATE_IDLE;
  bool torque_ = false;
  uint32_t cmd_id_ = 0;
  dure_node_v1_CmdStatus cmd_status_ = dure_node_v1_CmdStatus_CMD_STATUS_UNSPECIFIED;

  bool has_rx_ = false;
  uint64_t last_rx_us_ = 0;
  uint32_t tx_seq_ = 0;

  // 링크 추적 (resetLink로 초기화)
  bool has_seq_ = false;
  uint32_t last_seq_ = 0;
  uint32_t last_cmd_id_ = 0;
  struct AckEntry {
    uint32_t cmd_id;
    dure_node_v1_AckResult result;
  };
  AckEntry acks_[kAckMemory] = {};
  size_t ack_next_ = 0;
};

}  // namespace dure
