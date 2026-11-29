"""가상 로봇 실행.

    python -m dure_tools.virtual_robot --count 3
    → robot_id 1..3, UDP 47100..47102
"""

from __future__ import annotations

import argparse
import asyncio
import logging
from pathlib import Path

from dure_tools.robot_config import DEFAULT_ARM_CONFIG, load_joints
from dure_tools.virtual_robot.node import NodeTiming
from dure_tools.virtual_robot.server import DEFAULT_BASE_PORT, VirtualFleet


def main() -> None:
    p = argparse.ArgumentParser(description="Dure 가상 로봇 (노드 UDP 에뮬레이터)")
    p.add_argument("--count", type=int, default=1, help="띄울 노드 수")
    p.add_argument("--host", default="127.0.0.1", help="바인드 주소 (다른 PC에서 접속하려면 0.0.0.0)")
    p.add_argument("--base-port", type=int, default=DEFAULT_BASE_PORT, help="첫 노드 포트, 이후 +1씩")
    p.add_argument("--first-robot-id", type=int, default=1)
    p.add_argument("--config", type=Path, default=DEFAULT_ARM_CONFIG, help="로봇 종류 설정 YAML")
    p.add_argument("--timeout-ms", type=int, default=300, help="명령 타임아웃")
    p.add_argument("-v", "--verbose", action="store_true")
    args = p.parse_args()

    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(asctime)s %(levelname)s %(message)s",
    )
    fleet = VirtualFleet(
        count=args.count,
        joints=load_joints(args.config),
        host=args.host,
        base_port=args.base_port,
        first_robot_id=args.first_robot_id,
        timing=NodeTiming(command_timeout_s=args.timeout_ms / 1000.0),
    )

    async def run():
        async with fleet:
            await asyncio.Event().wait()

    try:
        asyncio.run(run())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
