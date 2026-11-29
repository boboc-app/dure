"""가상 로봇 노드 N대를 asyncio UDP로 띄운다."""

from __future__ import annotations

import asyncio
import logging
import time
from dataclasses import dataclass

from dure_tools.node_udp import codec, pb
from dure_tools.virtual_robot.node import JointSpec, NodeTiming, VirtualNode

log = logging.getLogger(__name__)

DEFAULT_BASE_PORT = 47100
STATE_PERIOD_S = 0.02  # 50 Hz


class _NodeProtocol(asyncio.DatagramProtocol):
    def __init__(self, node: VirtualNode, clock):
        self.node = node
        self.clock = clock
        self.transport: asyncio.DatagramTransport | None = None
        self.peer: tuple[str, int] | None = None
        self.rx_dropped = 0

    def connection_made(self, transport):
        self.transport = transport

    def datagram_received(self, data: bytes, addr):
        try:
            env = codec.decode(data)
        except codec.DecodeError as e:
            self.rx_dropped += 1
            log.debug("robot %d: drop packet from %s: %s", self.node.robot_id, addr, e)
            return
        if not self.node.accepts(env):
            self.rx_dropped += 1
            return
        if addr != self.peer:
            log.info("robot %d: peer %s", self.node.robot_id, addr)
            self.node.reset_link()
            self.peer = addr
        for reply in self.node.handle(env, self.clock()):
            self.send(reply)

    def send(self, env: pb.Envelope):
        if self.transport and self.peer:
            self.transport.sendto(codec.encode(env), self.peer)


@dataclass
class RunningNode:
    node: VirtualNode
    protocol: _NodeProtocol
    port: int


class VirtualFleet:
    """같은 프로세스 안의 가상 노드 여러 대. 테스트에서도 그대로 쓴다."""

    def __init__(
        self,
        count: int,
        joints: list[JointSpec],
        host: str = "127.0.0.1",
        base_port: int = DEFAULT_BASE_PORT,
        first_robot_id: int = 1,
        timing: NodeTiming = NodeTiming(),
        state_period_s: float = STATE_PERIOD_S,
    ):
        self.count = count
        self.joints = joints
        self.host = host
        self.base_port = base_port
        self.first_robot_id = first_robot_id
        self.timing = timing
        self.state_period_s = state_period_s
        self.nodes: list[RunningNode] = []
        self._t0 = time.monotonic()
        self._task: asyncio.Task | None = None

    def clock(self) -> float:
        """노드 시각 = 시작 후 경과 시간 [초] (실물 노드의 부팅 후 경과 시간에 해당)."""
        return time.monotonic() - self._t0

    async def start(self) -> None:
        loop = asyncio.get_running_loop()
        for i in range(self.count):
            node = VirtualNode(self.first_robot_id + i, self.joints, self.timing)
            transport, protocol = await loop.create_datagram_endpoint(
                lambda node=node: _NodeProtocol(node, self.clock),
                local_addr=(self.host, self.base_port + i if self.base_port else 0),
            )
            port = transport.get_extra_info("sockname")[1]
            self.nodes.append(RunningNode(node, protocol, port))
            log.info("robot %d listening on %s:%d", node.robot_id, self.host, port)
        self._task = asyncio.create_task(self._run())

    async def _run(self) -> None:
        while True:
            now = self.clock()
            for n in self.nodes:
                n.node.tick(now)
                n.protocol.send(n.node.make_state(now))
            await asyncio.sleep(self.state_period_s)

    async def stop(self) -> None:
        if self._task:
            self._task.cancel()
            try:
                await self._task
            except asyncio.CancelledError:
                pass
        for n in self.nodes:
            if n.protocol.transport:
                n.protocol.transport.close()

    async def __aenter__(self):
        await self.start()
        return self

    async def __aexit__(self, *exc):
        await self.stop()
