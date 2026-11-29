// NodeCore 동작 규칙 단위 테스트 (pio test -e native)
// tools/tests/test_virtual_node.py 와 같은 시나리오를 C++로 확인한다.

#include <unity.h>

#include <cmath>

#include "node_core.h"

namespace {

const dure::JointSpec kJoints[] = {
    {"j0", 1, -1.0f, 1.0f, 2.0f},
    {"j1", 2, -1.0f, 1.0f, 2.0f},
    {"j2", 3, -1.0f, 1.0f, 2.0f},
};
constexpr size_t kN = 3;

struct Harness {
  dure::NodeCore core{1, kJoints, kN, 300};
  uint64_t now_us = 0;
  uint32_t seq = 0;
  uint32_t cmd_id = 0;
  dure_node_v1_Envelope reply = dure_node_v1_Envelope_init_zero;

  dure_node_v1_Envelope envelope(pb_size_t tag) {
    dure_node_v1_Envelope e = dure_node_v1_Envelope_init_zero;
    e.version = 1;
    e.robot_id = 1;
    e.seq = ++seq;
    e.which_body = tag;
    return e;
  }

  bool send(const dure_node_v1_Envelope& e) { return core.handle(e, now_us, &reply); }

  // 이상적인 서보: 목표 위치가 곧 실제 위치
  void advance(double seconds, double heartbeat_every = 0) {
    const uint64_t step = 10000;
    const uint64_t end = now_us + static_cast<uint64_t>(seconds * 1e6);
    uint64_t last_hb = now_us;
    while (now_us < end) {
      now_us += step;
      if (heartbeat_every > 0 && now_us - last_hb >= static_cast<uint64_t>(heartbeat_every * 1e6)) {
        send(envelope(dure_node_v1_Envelope_heartbeat_tag));
        last_hb = now_us;
      }
      core.tick(now_us);
      core.setMeasured(core.setpoint());
    }
  }

  dure_node_v1_AckResult command(dure_node_v1_CommandKind kind) {
    auto e = envelope(dure_node_v1_Envelope_command_tag);
    e.body.command.cmd_id = ++cmd_id;
    e.body.command.kind = kind;
    TEST_ASSERT_TRUE(send(e));
    return reply.body.ack.result;
  }

  dure_node_v1_AckResult move(float a, float b, float c, uint32_t duration_ms, uint32_t id = 0) {
    auto e = envelope(dure_node_v1_Envelope_move_to_tag);
    e.body.move_to.cmd_id = id ? id : ++cmd_id;
    e.body.move_to.targets_count = 3;
    e.body.move_to.targets[0] = a;
    e.body.move_to.targets[1] = b;
    e.body.move_to.targets[2] = c;
    e.body.move_to.duration_ms = duration_ms;
    TEST_ASSERT_TRUE(send(e));
    return reply.body.ack.result;
  }

  void stream(float a, float b, float c, uint32_t duration_ms = 30) {
    auto e = envelope(dure_node_v1_Envelope_stream_setpoint_tag);
    e.body.stream_setpoint.targets_count = 3;
    e.body.stream_setpoint.targets[0] = a;
    e.body.stream_setpoint.targets[1] = b;
    e.body.stream_setpoint.targets[2] = c;
    e.body.stream_setpoint.duration_ms = duration_ms;
    send(e);
  }

  void estop() { send(envelope(dure_node_v1_Envelope_estop_tag)); }
};

}  // namespace

void setUp() {}
void tearDown() {}

void test_boots_idle_and_rejects_motion() {
  Harness h;
  TEST_ASSERT_EQUAL(dure_node_v1_SafetyState_SAFETY_STATE_IDLE, h.core.safety());
  TEST_ASSERT_EQUAL(dure_node_v1_AckResult_ACK_RESULT_REJECTED, h.move(0.5f, 0, 0, 100));
}

void test_move_to_reaches_target_and_reports_done() {
  Harness h;
  TEST_ASSERT_EQUAL(dure_node_v1_AckResult_ACK_RESULT_OK, h.command(dure_node_v1_CommandKind_COMMAND_KIND_TORQUE_ON));
  TEST_ASSERT_EQUAL(dure_node_v1_AckResult_ACK_RESULT_OK, h.move(0.5f, -0.5f, 0.2f, 500));
  h.advance(0.25, 0.1);
  TEST_ASSERT_EQUAL(dure_node_v1_CmdStatus_CMD_STATUS_RUNNING, h.core.cmdStatus());
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.25f, h.core.measured()[0]);
  h.advance(0.3, 0.1);
  TEST_ASSERT_EQUAL(dure_node_v1_CmdStatus_CMD_STATUS_DONE, h.core.cmdStatus());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.5f, h.core.measured()[1]);
}

void test_clamp_and_velocity_limit() {
  Harness h;
  h.command(dure_node_v1_CommandKind_COMMAND_KIND_TORQUE_ON);
  h.move(5.0f, -5.0f, 0, 0);  // 한계 ±1로 클램프, 1 rad / 2 rad/s = 0.5 s
  h.advance(0.25, 0.1);
  TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.5f, h.core.measured()[0]);
  h.advance(0.5, 0.1);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, h.core.measured()[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -1.0f, h.core.measured()[1]);
}

void test_invalid_targets() {
  Harness h;
  h.command(dure_node_v1_CommandKind_COMMAND_KIND_TORQUE_ON);
  TEST_ASSERT_EQUAL(dure_node_v1_AckResult_ACK_RESULT_INVALID, h.move(NAN, 0, 0, 100));
  TEST_ASSERT_EQUAL(dure_node_v1_AckResult_ACK_RESULT_INVALID, h.move(INFINITY, 0, 0, 100));
}

void test_duplicate_reliable_is_not_reapplied() {
  Harness h;
  h.command(dure_node_v1_CommandKind_COMMAND_KIND_TORQUE_ON);
  h.move(0.5f, 0, 0, 0, 10);
  h.advance(1.0, 0.1);
  h.stream(0, 0, 0, 0);
  h.advance(1.0, 0.1);
  TEST_ASSERT_EQUAL(dure_node_v1_AckResult_ACK_RESULT_OK, h.move(0.5f, 0, 0, 0, 10));
  h.advance(1.0, 0.1);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, h.core.measured()[0]);
}

void test_stream_preempts_move_to() {
  Harness h;
  h.command(dure_node_v1_CommandKind_COMMAND_KIND_TORQUE_ON);
  h.move(0.8f, 0, 0, 1000);
  h.advance(0.1, 0.05);
  h.stream(0, 0, 0);
  TEST_ASSERT_EQUAL(dure_node_v1_CmdStatus_CMD_STATUS_PREEMPTED, h.core.cmdStatus());
}

void test_timeout_holds_then_recovers() {
  Harness h;
  h.command(dure_node_v1_CommandKind_COMMAND_KIND_TORQUE_ON);
  h.move(0.8f, 0, 0, 1000);
  h.advance(0.2, 0.1);
  h.advance(0.5);  // 하트비트 끊김
  TEST_ASSERT_EQUAL(dure_node_v1_SafetyState_SAFETY_STATE_TIMEOUT, h.core.safety());
  TEST_ASSERT_EQUAL(dure_node_v1_CmdStatus_CMD_STATUS_FAILED, h.core.cmdStatus());
  const float held = h.core.measured()[0];
  TEST_ASSERT_TRUE(held > 0.1f && held < 0.8f);
  h.advance(0.5);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, held, h.core.measured()[0]);
  h.send(h.envelope(dure_node_v1_Envelope_heartbeat_tag));
  TEST_ASSERT_EQUAL(dure_node_v1_SafetyState_SAFETY_STATE_ACTIVE, h.core.safety());
}

void test_estop_latches_until_release() {
  Harness h;
  h.command(dure_node_v1_CommandKind_COMMAND_KIND_TORQUE_ON);
  h.move(0.8f, 0, 0, 1000);
  h.advance(0.2, 0.1);
  h.estop();
  TEST_ASSERT_EQUAL(dure_node_v1_SafetyState_SAFETY_STATE_ESTOP, h.core.safety());
  TEST_ASSERT_EQUAL(dure_node_v1_AckResult_ACK_RESULT_REJECTED, h.move(0, 0, 0, 100));
  TEST_ASSERT_EQUAL(dure_node_v1_AckResult_ACK_RESULT_REJECTED,
                    h.command(dure_node_v1_CommandKind_COMMAND_KIND_TORQUE_ON));
  h.advance(1.0);
  TEST_ASSERT_EQUAL(dure_node_v1_SafetyState_SAFETY_STATE_ESTOP, h.core.safety());
  TEST_ASSERT_EQUAL(dure_node_v1_AckResult_ACK_RESULT_OK,
                    h.command(dure_node_v1_CommandKind_COMMAND_KIND_ESTOP_RELEASE));
  TEST_ASSERT_EQUAL(dure_node_v1_SafetyState_SAFETY_STATE_ACTIVE, h.core.safety());
}

void test_fault_cleared_by_torque_off() {
  Harness h;
  h.command(dure_node_v1_CommandKind_COMMAND_KIND_TORQUE_ON);
  h.core.fault(h.now_us);
  TEST_ASSERT_EQUAL(dure_node_v1_SafetyState_SAFETY_STATE_FAULT, h.core.safety());
  TEST_ASSERT_FALSE(h.core.torqueEnabled());
  h.command(dure_node_v1_CommandKind_COMMAND_KIND_TORQUE_OFF);
  TEST_ASSERT_EQUAL(dure_node_v1_SafetyState_SAFETY_STATE_IDLE, h.core.safety());
}

void test_wrong_robot_id_ignored() {
  Harness h;
  auto e = h.envelope(dure_node_v1_Envelope_estop_tag);
  e.robot_id = 2;
  h.send(e);
  TEST_ASSERT_EQUAL(dure_node_v1_SafetyState_SAFETY_STATE_IDLE, h.core.safety());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_boots_idle_and_rejects_motion);
  RUN_TEST(test_move_to_reaches_target_and_reports_done);
  RUN_TEST(test_clamp_and_velocity_limit);
  RUN_TEST(test_invalid_targets);
  RUN_TEST(test_duplicate_reliable_is_not_reapplied);
  RUN_TEST(test_stream_preempts_move_to);
  RUN_TEST(test_timeout_holds_then_recovers);
  RUN_TEST(test_estop_latches_until_release);
  RUN_TEST(test_fault_cleared_by_torque_off);
  RUN_TEST(test_wrong_robot_id_ignored);
  return UNITY_END();
}
