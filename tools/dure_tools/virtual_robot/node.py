"""가상 로봇 노드의 동작 로직 (네트워크·시계와 분리).

ESP32 펌웨어(robots/arm/firmware/src/node_core.*)와 같은 규칙을 따른다.
규칙의 출처: protocol/node-udp/README.md ("노드 동작 규칙", "스켈레톤에서 임시로 정한 것")

시간은 모두 호출 측이 넘겨주는 `now` [초]를 쓴다. 테스트에서 가짜 시계를 쓰기 위함이다.
"""

from __future__ import annotations

import math
from collections import OrderedDict
from dataclasses import dataclass

from dure_tools.node_udp import codec, pb
from dure_tools.node_udp.codec import Delivery

ACK_MEMORY = 8  # 기억해 두는 최근 Ack 수 (재전송된 Reliable 명령에 다시 보낼 것)


@dataclass(frozen=True)
class JointSpec:
    name: str
    min_rad: float
    max_rad: float
    max_vel_rad_s: float

    def clamp(self, value: float) -> float:
        return min(max(value, self.min_rad), self.max_rad)


@dataclass(frozen=True)
class NodeTiming:
    command_timeout_s: float = 0.3


class Interpolator:
    """현재 위치 → 목표를 정해진 시간에 선형 보간. 전 관절이 함께 도착한다."""

    def __init__(self, positions: list[float]):
        self._start = list(positions)
        self._goal = list(positions)
        self._t0 = 0.0
        self._duration = 0.0

    def retarget(self, current: list[float], goal: list[float], duration_s: float, now: float) -> None:
        self._start = list(current)
        self._goal = list(goal)
        self._t0 = now
        self._duration = max(duration_s, 0.0)

    def hold(self, current: list[float], now: float) -> None:
        self.retarget(current, current, 0.0, now)

    def sample(self, now: float) -> list[float]:
        if self._duration <= 0.0:
            return list(self._goal)
        a = min(max((now - self._t0) / self._duration, 0.0), 1.0)
        return [s + (g - s) * a for s, g in zip(self._start, self._goal)]

    def done(self, now: float) -> bool:
        return now - self._t0 >= self._duration


class VirtualNode:
    """로봇 노드 1대. 서보는 명령을 그대로 따라가는 이상적인 모델이다."""

    def __init__(
        self,
        robot_id: int,
        joints: list[JointSpec],
        timing: NodeTiming = NodeTiming(),
        initial_positions: list[float] | None = None,
    ):
        self.robot_id = robot_id
        self.joints = joints
        self.timing = timing
        start = initial_positions or [j.clamp(0.0) for j in joints]
        self.positions = [j.clamp(p) for j, p in zip(joints, start)]
        self.interp = Interpolator(self.positions)

        self.safety = pb.SAFETY_STATE_IDLE
        self.torque = False
        self.cmd_id = 0
        self.cmd_status = pb.CMD_STATUS_UNSPECIFIED

        self._last_rx: float | None = None
        self._tx_seq = 0
        self.reset_link()

    # ---------- 링크 ----------

    def reset_link(self) -> None:
        """송신 측(피어)이 바뀌면 seq·cmd_id 추적을 처음부터 다시 한다 (임시 규칙)."""
        self._last_seq: int | None = None
        self._last_cmd_id = 0
        self._acks: OrderedDict[int, int] = OrderedDict()

    def accepts(self, env: pb.Envelope) -> bool:
        return env.version == codec.PROTOCOL_VERSION and env.robot_id == self.robot_id

    def handle(self, env: pb.Envelope, now: float) -> list[pb.Envelope]:
        """수신한 봉투를 처리하고 바로 보낼 응답(Ack)을 돌려준다."""
        if not self.accepts(env):
            return []
        self._advance(now)
        self._last_rx = now
        if self.safety == pb.SAFETY_STATE_TIMEOUT:
            self.safety = pb.SAFETY_STATE_ACTIVE
            self.interp.hold(self.positions, now)

        kind = codec.body_kind(env)
        delivery = codec.DELIVERY[kind]
        stale = self._last_seq is not None and not codec.seq_newer(env.seq, self._last_seq)
        if not stale:
            self._last_seq = env.seq

        if delivery is Delivery.ESTOP:
            self._enter_estop(now)
            return []
        if delivery is Delivery.STREAM:
            if not stale and kind == "stream_setpoint":
                self._on_stream_setpoint(env.stream_setpoint, now)
            return []
        if kind == "move_to":
            return self._reliable(env.move_to.cmd_id, lambda: self._on_move_to(env.move_to, now), now)
        if kind == "command":
            return self._reliable(env.command.cmd_id, lambda: self._on_command(env.command, now), now)
        return []  # 노드 → 서버 방향 메시지(State, Ack)는 무시

    def _reliable(self, cmd_id: int, apply, now: float) -> list[pb.Envelope]:
        if cmd_id == 0:
            return [self._ack(0, pb.ACK_RESULT_INVALID, now)]
        if cmd_id in self._acks:  # 재전송: 다시 적용하지 않고 기억한 Ack만 보냄
            return [self._ack(cmd_id, self._acks[cmd_id], now)]
        if self._last_cmd_id and not codec.seq_newer(cmd_id, self._last_cmd_id):
            return []  # 이미 지나간 명령인데 Ack도 잊음 → 무시
        result = apply()
        self._last_cmd_id = cmd_id
        self._acks[cmd_id] = result
        while len(self._acks) > ACK_MEMORY:
            self._acks.popitem(last=False)
        return [self._ack(cmd_id, result, now)]

    # ---------- 명령 처리 ----------

    def _valid_targets(self, targets) -> bool:
        return len(targets) == len(self.joints) and all(math.isfinite(t) for t in targets)

    def _retarget(self, targets, duration_ms: int, now: float) -> None:
        goal = [j.clamp(t) for j, t in zip(self.joints, targets)]
        # 속도 제한: 가장 느린 관절에 맞춰 보간 시간을 늘린다 (동시 도착 유지)
        needed = max(
            (abs(g - p) / j.max_vel_rad_s for j, g, p in zip(self.joints, goal, self.positions)),
            default=0.0,
        )
        self.interp.retarget(self.positions, goal, max(duration_ms / 1000.0, needed), now)

    def _on_stream_setpoint(self, sp: pb.StreamSetpoint, now: float) -> None:
        if self.safety != pb.SAFETY_STATE_ACTIVE or not self._valid_targets(sp.targets):
            return
        if self.cmd_status == pb.CMD_STATUS_RUNNING:
            self.cmd_status = pb.CMD_STATUS_PREEMPTED
        self._retarget(sp.targets, sp.duration_ms, now)

    def _on_move_to(self, m: pb.MoveTo, now: float) -> int:
        if not self._valid_targets(m.targets):
            return pb.ACK_RESULT_INVALID
        if self.safety != pb.SAFETY_STATE_ACTIVE:
            return pb.ACK_RESULT_REJECTED
        self.cmd_id = m.cmd_id
        self.cmd_status = pb.CMD_STATUS_RUNNING
        self._retarget(m.targets, m.duration_ms, now)
        return pb.ACK_RESULT_OK

    def _on_command(self, c: pb.Command, now: float) -> int:
        if c.kind == pb.COMMAND_KIND_TORQUE_ON:
            if self.safety in (pb.SAFETY_STATE_ESTOP, pb.SAFETY_STATE_FAULT):
                return pb.ACK_RESULT_REJECTED
            if self.safety == pb.SAFETY_STATE_IDLE:
                self.torque = True
                self.interp.hold(self.positions, now)
                self.safety = pb.SAFETY_STATE_ACTIVE
            return pb.ACK_RESULT_OK
        if c.kind == pb.COMMAND_KIND_TORQUE_OFF:
            self._stop_motion(now)
            self.torque = False
            if self.safety in (pb.SAFETY_STATE_ACTIVE, pb.SAFETY_STATE_FAULT):
                self.safety = pb.SAFETY_STATE_IDLE
            return pb.ACK_RESULT_OK
        if c.kind == pb.COMMAND_KIND_ESTOP_RELEASE:
            if self.safety == pb.SAFETY_STATE_ESTOP:
                self.interp.hold(self.positions, now)
                self.safety = pb.SAFETY_STATE_ACTIVE if self.torque else pb.SAFETY_STATE_IDLE
            return pb.ACK_RESULT_OK
        return pb.ACK_RESULT_INVALID

    def _stop_motion(self, now: float) -> None:
        self.interp.hold(self.positions, now)
        if self.cmd_status == pb.CMD_STATUS_RUNNING:
            self.cmd_status = pb.CMD_STATUS_FAILED

    def _enter_estop(self, now: float) -> None:
        self._stop_motion(now)  # 토크는 그대로: 켜져 있었으면 그 자리에서 버틴다
        self.safety = pb.SAFETY_STATE_ESTOP

    def inject_fault(self, now: float) -> None:
        """서보 과부하·과열을 흉내 낸다 (테스트·데모용)."""
        self._stop_motion(now)
        self.torque = False
        self.safety = pb.SAFETY_STATE_FAULT

    # ---------- 주기 처리 ----------

    def tick(self, now: float) -> None:
        if (
            self.safety == pb.SAFETY_STATE_ACTIVE
            and self._last_rx is not None
            and now - self._last_rx > self.timing.command_timeout_s
        ):
            self._advance(now)
            self._stop_motion(now)
            self.safety = pb.SAFETY_STATE_TIMEOUT
        self._advance(now)

    def _advance(self, now: float) -> None:
        """보간기를 now까지 진행해 위치를 갱신한다. 이상적인 서보라 명령 위치 = 실제 위치."""
        if self.torque and self.safety in (pb.SAFETY_STATE_ACTIVE, pb.SAFETY_STATE_TIMEOUT):
            self.positions = self.interp.sample(now)
            if self.cmd_status == pb.CMD_STATUS_RUNNING and self.interp.done(now):
                self.cmd_status = pb.CMD_STATUS_DONE

    def make_state(self, now: float) -> pb.Envelope:
        n = len(self.joints)
        state = pb.State(
            positions=self.positions,
            loads=[0.0] * n,
            temps_c=[30] * n,
            servo_errors=[0] * n,
            safety_state=self.safety,
            cmd_id=self.cmd_id,
            cmd_status=self.cmd_status,
        )
        return self._envelope(now, state=state)

    def _ack(self, cmd_id: int, result: int, now: float) -> pb.Envelope:
        return self._envelope(now, ack=pb.Ack(cmd_id=cmd_id, result=result))

    def _envelope(self, now: float, **body) -> pb.Envelope:
        self._tx_seq = (self._tx_seq + 1) & 0xFFFFFFFF
        return pb.Envelope(
            version=codec.PROTOCOL_VERSION,
            robot_id=self.robot_id,
            seq=self._tx_seq,
            timestamp_us=int(now * 1_000_000),
            **body,
        )
