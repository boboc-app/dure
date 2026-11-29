"""가상 로봇 여러 대를 실제 UDP로 띄우고 NodeLink로 제어한다."""

import asyncio

import pytest

from dure_tools.node_udp import pb
from dure_tools.node_udp.link import NodeLink
from dure_tools.robot_config import load_joints
from dure_tools.virtual_robot.server import VirtualFleet


def run(coro):
    return asyncio.run(asyncio.wait_for(coro, timeout=15))


def test_arm_config_loads():
    joints = load_joints()
    assert [j.name for j in joints][:2] == ["shoulder_pan", "shoulder_lift"]
    assert len(joints) == 6


def test_fleet_of_three_moves_independently():
    async def scenario():
        joints = load_joints()
        async with VirtualFleet(count=3, joints=joints, base_port=0) as fleet:
            links = [
                await NodeLink("127.0.0.1", n.port, n.node.robot_id).open() for n in fleet.nodes
            ]
            try:
                for link in links:
                    assert await link.command(pb.COMMAND_KIND_TORQUE_ON) == pb.ACK_RESULT_OK
                    link.start_heartbeat()

                results = []
                for i, link in enumerate(links):
                    targets = [0.1 * (i + 1)] + [0.0] * (len(joints) - 1)
                    results.append(await link.move_to(targets, 200))
                assert all(r == pb.ACK_RESULT_OK for _, r in results)

                for (cmd_id, _), link, i in zip(results, links, range(3)):
                    s = await link.wait_state(
                        lambda s, c=cmd_id: s.cmd_id == c and s.cmd_status == pb.CMD_STATUS_DONE,
                        timeout=3,
                    )
                    assert s.positions[0] == pytest.approx(0.1 * (i + 1), abs=1e-4)

                await links[1].estop()
                s = await links[1].wait_state(lambda s: s.safety_state == pb.SAFETY_STATE_ESTOP)
                assert s.safety_state == pb.SAFETY_STATE_ESTOP
                # 다른 로봇은 영향 없음
                s0 = await links[0].wait_state()
                assert s0.safety_state == pb.SAFETY_STATE_ACTIVE
            finally:
                for link in links:
                    await link.close()

    run(scenario())


def test_node_times_out_without_heartbeat():
    async def scenario():
        async with VirtualFleet(count=1, joints=load_joints(), base_port=0) as fleet:
            n = fleet.nodes[0]
            async with NodeLink("127.0.0.1", n.port, 1) as link:
                assert await link.command(pb.COMMAND_KIND_TORQUE_ON) == pb.ACK_RESULT_OK
                s = await link.wait_state(
                    lambda s: s.safety_state == pb.SAFETY_STATE_TIMEOUT, timeout=2
                )
                assert s.safety_state == pb.SAFETY_STATE_TIMEOUT

    run(scenario())
