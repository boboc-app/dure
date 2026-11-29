# tools

Python 개발 도구. 실물 로봇이 1대일 때도 가상 로봇으로 다중 로봇을 테스트하는 것이 주 목적이다.

| 모듈 | 내용 |
|---|---|
| `dure_tools.node_udp.codec` | 노드 UDP 패킷 코덱 (기준 구현), 메시지 부류 표 `DELIVERY` |
| `dure_tools.node_udp.link` | 제어 측 asyncio 클라이언트 (재전송, 하트비트, State 수신) |
| `dure_tools.virtual_robot` | 가상 로봇: 실물 노드와 같은 UDP 프로토콜·동작 규칙을 쓰는 에뮬레이터 |
| `dure_tools.cli` | `dure-node` 디버그 CLI (실물·가상 모두) |

## 설치

```bash
cd tools
python -m venv .venv && source .venv/bin/activate
make install   # pip install -e '.[dev]'
make proto     # protocol/node-udp/node.proto → dure_tools/_gen/
make test
```

## 가상 로봇

```bash
dure-virtual-robot --count 3          # robot_id 1..3, UDP 47100..47102
dure-virtual-robot --host 0.0.0.0     # 다른 PC에서 접속 허용
```

관절 수·한계는 `robots/arm/config/arm.yaml`을 읽는다 (`--config`로 변경).

## CLI

```bash
dure-node torque-on
dure-node move 0.5 -0.3 0.2 0 0 0.8 --duration-ms 1000
dure-node sine --joint 4 --amp 0.4 --seconds 5      # StreamSetpoint
dure-node state --seconds 3
dure-node estop
dure-node release
dure-node --port 47101 --robot-id 2 torque-on       # 다른 로봇
```

한 로봇에 제어 측은 하나만 붙인다. 제어 서버(`node_link_node`)가 붙어 있는 로봇에 CLI를 함께 쓰면 응답 주소가 번갈아 바뀐다.

## 이후

- 캘리브레이션 스크립트 (실물 서보)
- MQTT 디버그 구독기 (`protocol/fleet-mqtt` 설계 후)
- 테스트 벡터 생성기 (`protocol/node-udp/test-vectors/`)
