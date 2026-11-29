"""가상 노드 동작 규칙 (protocol/node-udp/README.md) — 가짜 시계로 결정적으로 검사한다."""

import math

import pytest

from dure_tools.node_udp import pb
from dure_tools.virtual_robot.node import JointSpec, NodeTiming, VirtualNode

JOINTS = [JointSpec(f"j{i}", -1.0, 1.0, 2.0) for i in range(3)]


class Harness:
    def __init__(self):
        self.node = VirtualNode(1, JOINTS, NodeTiming(command_timeout_s=0.3))
        self.now = 0.0
        self.seq = 0
        self.cmd_id = 0

    def send(self, seq=None, robot_id=1, version=1, **body):
        if seq is None:
            self.seq += 1
            seq = self.seq
        env = pb.Envelope(version=version, robot_id=robot_id, seq=seq, **body)
        return self.node.handle(env, self.now)

    def advance(self, dt, heartbeat_every=None):
        """dt초 진행. heartbeat_every가 있으면 그 간격으로 하트비트를 보낸다."""
        step = 0.01
        t_end = self.now + dt
        last_hb = self.now
        while self.now < t_end - 1e-9:
            self.now = round(self.now + step, 6)
            if heartbeat_every and self.now - last_hb >= heartbeat_every:
                self.heartbeat()
                last_hb = self.now
            self.node.tick(self.now)

    def heartbeat(self):
        return self.send(heartbeat=pb.Heartbeat())

    def command(self, kind, cmd_id=None):
        if cmd_id is None:
            self.cmd_id += 1
            cmd_id = self.cmd_id
        return self.send(command=pb.Command(cmd_id=cmd_id, kind=kind))

    def move(self, targets, duration_ms, cmd_id=None):
        if cmd_id is None:
            self.cmd_id += 1
            cmd_id = self.cmd_id
        return self.send(move_to=pb.MoveTo(cmd_id=cmd_id, targets=targets, duration_ms=duration_ms))

    def stream(self, targets, duration_ms=30, seq=None):
        return self.send(seq=seq, stream_setpoint=pb.StreamSetpoint(targets=targets, duration_ms=duration_ms))

    def state(self):
        return self.node.make_state(self.now).state


def ack_result(replies):
    assert len(replies) == 1 and replies[0].WhichOneof("body") == "ack"
    return replies[0].ack.result


@pytest.fixture
def h():
    return Harness()


@pytest.fixture
def active(h):
    assert ack_result(h.command(pb.COMMAND_KIND_TORQUE_ON)) == pb.ACK_RESULT_OK
    return h


def test_boots_idle_and_rejects_motion(h):
    assert h.state().safety_state == pb.SAFETY_STATE_IDLE
    assert ack_result(h.move([0.5, 0, 0], 100)) == pb.ACK_RESULT_REJECTED


def test_torque_on_activates(active):
    assert active.state().safety_state == pb.SAFETY_STATE_ACTIVE


def test_move_to_reaches_target_and_reports_done(active):
    assert ack_result(active.move([0.5, -0.5, 0.2], 500)) == pb.ACK_RESULT_OK
    active.advance(0.25, heartbeat_every=0.1)
    s = active.state()
    assert s.cmd_status == pb.CMD_STATUS_RUNNING
    assert s.positions[0] == pytest.approx(0.25, abs=0.02)
    active.advance(0.3, heartbeat_every=0.1)
    s = active.state()
    assert s.cmd_status == pb.CMD_STATUS_DONE
    assert list(s.positions) == pytest.approx([0.5, -0.5, 0.2])


def test_targets_are_clamped_to_joint_limits(active):
    active.move([5.0, -5.0, 0], 0)
    active.advance(2.0, heartbeat_every=0.1)
    assert list(active.state().positions) == pytest.approx([1.0, -1.0, 0.0])


def test_velocity_limit_stretches_duration(active):
    active.move([1.0, 0, 0], 0)  # 1 rad, 최대 2 rad/s → 0.5 s 걸려야 함
    active.advance(0.25, heartbeat_every=0.1)
    assert active.state().positions[0] == pytest.approx(0.5, abs=0.03)


@pytest.mark.parametrize("targets", [[0.1, 0.2], [0.1, 0.2, 0.3, 0.4], [math.nan, 0, 0], [math.inf, 0, 0]])
def test_invalid_targets(active, targets):
    assert ack_result(active.move(targets, 100)) == pb.ACK_RESULT_INVALID


def test_cmd_id_zero_is_invalid(active):
    assert ack_result(active.move([0, 0, 0], 100, cmd_id=0)) == pb.ACK_RESULT_INVALID


def test_duplicate_reliable_is_not_reapplied(active):
    active.move([0.5, 0, 0], 0, cmd_id=10)
    active.advance(1.0, heartbeat_every=0.1)
    active.stream([0.0, 0, 0], 0)
    active.advance(1.0, heartbeat_every=0.1)
    # 재전송된 cmd_id=10: Ack만 다시 오고 움직이지 않는다
    assert ack_result(active.move([0.5, 0, 0], 0, cmd_id=10)) == pb.ACK_RESULT_OK
    active.advance(1.0, heartbeat_every=0.1)
    assert active.state().positions[0] == pytest.approx(0.0)


def test_old_forgotten_reliable_is_ignored(active):
    active.move([0.1, 0, 0], 0, cmd_id=100)
    for cid in range(101, 101 + 20):
        active.command(pb.COMMAND_KIND_TORQUE_ON, cmd_id=cid)
    assert active.move([0.9, 0, 0], 0, cmd_id=100) == []


def test_stream_preempts_move_to(active):
    active.move([0.8, 0, 0], 1000)
    active.advance(0.1, heartbeat_every=0.05)
    active.stream([0.0, 0, 0])
    s = active.state()
    assert s.cmd_status == pb.CMD_STATUS_PREEMPTED


def test_new_move_to_replaces_running_one(active):
    active.move([0.8, 0, 0], 1000, cmd_id=20)
    active.advance(0.1, heartbeat_every=0.05)
    active.move([-0.8, 0, 0], 1000, cmd_id=21)
    s = active.state()
    assert (s.cmd_id, s.cmd_status) == (21, pb.CMD_STATUS_RUNNING)


def test_stale_stream_setpoint_dropped(active):
    active.stream([0.5, 0, 0], 0, seq=100)
    active.stream([-0.5, 0, 0], 0, seq=99)  # 늦게 도착한 옛 패킷
    active.advance(1.0, heartbeat_every=None)
    assert active.state().positions[0] == pytest.approx(0.5)


def test_timeout_holds_position_then_recovers(active):
    active.move([0.8, 0, 0], 1000)
    active.advance(0.2, heartbeat_every=0.1)
    active.advance(0.5)  # 하트비트 끊김
    s = active.state()
    assert s.safety_state == pb.SAFETY_STATE_TIMEOUT
    assert s.cmd_status == pb.CMD_STATUS_FAILED
    held = s.positions[0]
    assert 0.1 < held < 0.8
    active.advance(0.5)
    assert active.state().positions[0] == pytest.approx(held)
    active.heartbeat()
    assert active.state().safety_state == pb.SAFETY_STATE_ACTIVE


def test_idle_does_not_time_out(h):
    h.heartbeat()
    h.advance(1.0)
    assert h.state().safety_state == pb.SAFETY_STATE_IDLE


def test_estop_latches_until_release(active):
    active.move([0.8, 0, 0], 1000)
    active.advance(0.2, heartbeat_every=0.1)
    active.send(estop=pb.EStop())
    s = active.state()
    assert s.safety_state == pb.SAFETY_STATE_ESTOP
    assert s.cmd_status == pb.CMD_STATUS_FAILED
    held = s.positions[0]

    assert ack_result(active.move([0, 0, 0], 100)) == pb.ACK_RESULT_REJECTED
    assert ack_result(active.command(pb.COMMAND_KIND_TORQUE_ON)) == pb.ACK_RESULT_REJECTED
    active.stream([0, 0, 0])
    active.advance(1.0)  # 하트비트가 끊겨도 ESTOP 유지
    s = active.state()
    assert s.safety_state == pb.SAFETY_STATE_ESTOP
    assert s.positions[0] == pytest.approx(held)

    assert ack_result(active.command(pb.COMMAND_KIND_ESTOP_RELEASE)) == pb.ACK_RESULT_OK
    assert active.state().safety_state == pb.SAFETY_STATE_ACTIVE


def test_estop_release_with_torque_off_goes_idle(active):
    active.send(estop=pb.EStop())
    assert ack_result(active.command(pb.COMMAND_KIND_TORQUE_OFF)) == pb.ACK_RESULT_OK
    assert active.state().safety_state == pb.SAFETY_STATE_ESTOP
    active.command(pb.COMMAND_KIND_ESTOP_RELEASE)
    assert active.state().safety_state == pb.SAFETY_STATE_IDLE


def test_fault_cleared_by_torque_off(active):
    active.node.inject_fault(active.now)
    assert active.state().safety_state == pb.SAFETY_STATE_FAULT
    assert ack_result(active.command(pb.COMMAND_KIND_TORQUE_ON)) == pb.ACK_RESULT_REJECTED
    active.command(pb.COMMAND_KIND_TORQUE_OFF)
    assert active.state().safety_state == pb.SAFETY_STATE_IDLE


def test_wrong_robot_id_and_version_ignored(active):
    assert active.send(robot_id=2, estop=pb.EStop()) == []
    assert active.send(version=2, estop=pb.EStop()) == []
    assert active.state().safety_state == pb.SAFETY_STATE_ACTIVE


def test_reset_link_accepts_restarted_sender(active):
    active.move([0.5, 0, 0], 0, cmd_id=50)
    active.node.reset_link()  # 새 피어 (예: CLI 재실행)
    assert ack_result(active.move([0.2, 0, 0], 0, cmd_id=1)) == pb.ACK_RESULT_OK
