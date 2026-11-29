"""생성된 protobuf 모듈을 한곳에서 가져온다.

    from dure_tools.node_udp import pb
    env = pb.Envelope(version=1, robot_id=1, heartbeat=pb.Heartbeat())
"""

try:
    from dure_tools._gen.node_pb2 import *  # noqa: F401,F403
    from dure_tools._gen.node_pb2 import (  # noqa: F401
        Ack,
        AckResult,
        CmdStatus,
        Command,
        CommandKind,
        Envelope,
        EStop,
        Heartbeat,
        MoveTo,
        SafetyState,
        State,
        StreamSetpoint,
    )
except ImportError as e:  # pragma: no cover
    raise ImportError(
        "node_pb2가 없습니다. 먼저 코드를 생성하세요: make -C tools proto"
    ) from e
