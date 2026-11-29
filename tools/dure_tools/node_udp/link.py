"""제어 측에서 노드 1대와 통신하는 asyncio 클라이언트.

tools CLI와 테스트에서 쓴다. 이후 제어 서버(C++)가 같은 역할을 맡는다.
"""

from __future__ import annotations

import asyncio
import logging
import time
from collections.abc import Callable

from dure_tools.node_udp import codec, pb

log = logging.getLogger(__name__)

DEFAULT_PORT = 47100
HEARTBEAT_PERIOD_S = 0.1
RETRY_INTERVAL_S = 0.05
MAX_RETRIES = 10
ESTOP_REPEAT = 5


class _Protocol(asyncio.DatagramProtocol):
    def __init__(self, link: NodeLink):
        self.link = link

    def datagram_received(self, data: bytes, addr):
        try:
            env = codec.decode(data)
        except codec.DecodeError as e:
            log.debug("drop packet from %s: %s", addr, e)
            return
        self.link._on_envelope(env)


class NodeLink:
    def __init__(
        self,
        host: str,
        port: int = DEFAULT_PORT,
        robot_id: int = 1,
        *,
        retry_interval_s: float = RETRY_INTERVAL_S,
        max_retries: int = MAX_RETRIES,
    ):
        self.addr = (host, port)
        self.robot_id = robot_id
        self.retry_interval_s = retry_interval_s
        self.max_retries = max_retries

        self.state: pb.State | None = None
        self._seq = 0
        self._cmd_id = 0
        self._t0 = time.monotonic()
        self._transport: asyncio.DatagramTransport | None = None
        self._last_rx_seq: int | None = None
        self._acks: dict[int, asyncio.Future] = {}
        self._state_changed = asyncio.Condition()
        self._heartbeat_task: asyncio.Task | None = None

    # ---------- 연결 ----------

    async def open(self) -> NodeLink:
        loop = asyncio.get_running_loop()
        self._transport, _ = await loop.create_datagram_endpoint(
            lambda: _Protocol(self), remote_addr=self.addr
        )
        return self

    async def close(self) -> None:
        self.stop_heartbeat()
        if self._transport:
            self._transport.close()

    async def __aenter__(self):
        return await self.open()

    async def __aexit__(self, *exc):
        await self.close()

    # ---------- 송신 ----------

    def _send(self, **body) -> None:
        self._seq = (self._seq + 1) & 0xFFFFFFFF
        env = pb.Envelope(
            version=codec.PROTOCOL_VERSION,
            robot_id=self.robot_id,
            seq=self._seq,
            timestamp_us=int((time.monotonic() - self._t0) * 1_000_000),
            **body,
        )
        assert self._transport is not None, "open() first"
        self._transport.sendto(codec.encode(env))

    def _next_cmd_id(self) -> int:
        self._cmd_id = self._cmd_id % 0xFFFFFFFF + 1  # 0은 "없음"이라 건너뛴다
        return self._cmd_id

    async def _send_reliable(self, cmd_id: int, **body) -> int:
        """Ack가 올 때까지 재전송하고 AckResult를 돌려준다."""
        fut = asyncio.get_running_loop().create_future()
        self._acks[cmd_id] = fut
        try:
            for _ in range(self.max_retries):
                self._send(**body)
                try:
                    return await asyncio.wait_for(asyncio.shield(fut), self.retry_interval_s)
                except asyncio.TimeoutError:
                    continue
            raise TimeoutError(f"no ack for cmd_id={cmd_id}")
        finally:
            self._acks.pop(cmd_id, None)

    async def move_to(self, targets: list[float], duration_ms: int) -> tuple[int, int]:
        """(cmd_id, AckResult)"""
        cmd_id = self._next_cmd_id()
        msg = pb.MoveTo(cmd_id=cmd_id, targets=targets, duration_ms=duration_ms)
        return cmd_id, await self._send_reliable(cmd_id, move_to=msg)

    async def command(self, kind: int) -> int:
        cmd_id = self._next_cmd_id()
        return await self._send_reliable(cmd_id, command=pb.Command(cmd_id=cmd_id, kind=kind))

    def stream_setpoint(self, targets: list[float], duration_ms: int) -> None:
        self._send(stream_setpoint=pb.StreamSetpoint(targets=targets, duration_ms=duration_ms))

    def heartbeat(self) -> None:
        self._send(heartbeat=pb.Heartbeat())

    async def estop(self, repeat: int = ESTOP_REPEAT, interval_s: float = 0.01) -> None:
        for _ in range(repeat):
            self._send(estop=pb.EStop())
            await asyncio.sleep(interval_s)

    def start_heartbeat(self, period_s: float = HEARTBEAT_PERIOD_S) -> None:
        async def loop():
            while True:
                self.heartbeat()
                await asyncio.sleep(period_s)

        if self._heartbeat_task is None:
            self._heartbeat_task = asyncio.create_task(loop())

    def stop_heartbeat(self) -> None:
        if self._heartbeat_task:
            self._heartbeat_task.cancel()
            self._heartbeat_task = None

    # ---------- 수신 ----------

    def _on_envelope(self, env: pb.Envelope) -> None:
        if env.version != codec.PROTOCOL_VERSION or env.robot_id != self.robot_id:
            return
        kind = env.WhichOneof("body")
        if kind == "ack":
            fut = self._acks.get(env.ack.cmd_id)
            if fut and not fut.done():
                fut.set_result(env.ack.result)
        elif kind == "state":
            if self._last_rx_seq is not None and not codec.seq_newer(env.seq, self._last_rx_seq):
                return  # Stream: 오래된 seq는 버림
            self._last_rx_seq = env.seq
            self.state = env.state
            asyncio.ensure_future(self._notify_state())

    async def _notify_state(self) -> None:
        async with self._state_changed:
            self._state_changed.notify_all()

    async def wait_state(
        self, predicate: Callable[[pb.State], bool] = lambda s: True, timeout: float = 1.0
    ) -> pb.State:
        async def wait():
            async with self._state_changed:
                await self._state_changed.wait_for(
                    lambda: self.state is not None and predicate(self.state)
                )
                return self.state

        return await asyncio.wait_for(wait(), timeout)
