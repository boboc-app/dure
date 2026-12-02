# tools

PC에서 쓰는 Python 스크립트. `protocol/`의 `.proto`는 스크립트가 실행할 때 컴파일하므로, 생성 코드를 따로 만들거나 커밋하지 않는다.

## 준비

저장소 루트에서:

```bash
python3 -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
pip install -r tools/requirements.txt
```

## send_node_packet.py

[노드 UDP 프로토콜](../protocol/node-udp/) 테스트 패킷을 로봇 노드로 보낸다. Envelope에 CRC-32를 붙여 보내고, 보낸 내용을 한 줄씩 출력한다.

> 로봇팔 펌웨어는 지금 서보 1개를 시리얼 명령으로 구동하는 단계라 제어 채널을 열지 않는다. 이 송신기는 제어 채널을 다시 붙이면 쓴다.

```bash
python tools/send_node_packet.py <노드 IP> <메시지> [옵션]
```

| 메시지 | 보내는 것 | 메시지별 옵션 |
|---|---|---|
| `heartbeat` | Heartbeat | |
| `estop` | EStop | |
| `move-to RAD...` | MoveTo (관절별 목표 위치, rad) | `--duration-ms` (기본 2000), `--cmd-id` |
| `stream RAD...` | StreamSetpoint | `--duration-ms` (기본 `--interval-ms`의 1.5배) |
| `command KIND` | Command (`torque-on`, `torque-off`, `estop-release`) | `--cmd-id` |

공통 옵션은 메시지 뒤에 쓴다.

| 옵션 | 기본값 | |
|---|---|---|
| `--port` | 47000 | 노드 설정의 `control.port`와 같아야 한다 (임시값) |
| `--robot-id` | 1 | 노드 설정의 `node.robot_id`와 같아야 받는다 |
| `--protocol-version` | 1 | |
| `--seq` | 1 | 첫 패킷의 seq. 이후 1씩 증가 |
| `--count` | 1 | 보낼 횟수. 0이면 Ctrl+C까지 |
| `--interval-ms` | 100 | 반복 간격 |
| `--bad-crc` | | CRC를 일부러 틀리게 보낸다 |

```bash
python tools/send_node_packet.py 192.168.0.42 heartbeat
python tools/send_node_packet.py 192.168.0.42 move-to 0 -0.5 0 0 0 0 --duration-ms 1500
python tools/send_node_packet.py 192.168.0.42 stream 0 0.1 0 0 0 0 --count 0 --interval-ms 33
python tools/send_node_packet.py 192.168.0.42 command torque-on
python tools/send_node_packet.py 192.168.0.42 estop --count 5 --interval-ms 10
```

- 노드 IP는 노드 시리얼의 `[wifi] 연결됨 IP=...`에서 본다. 모르면 브로드캐스트 주소(예: `192.168.0.255`)로도 보낼 수 있다. 다만 무선 브로드캐스트는 재전송이 없어 잃어버리기 쉽다.
- `cmd_id` 기본값은 실행할 때마다 달라진다. 프로토콜상 노드는 같은 cmd_id를 재전송으로 보고 다시 적용하지 않기 때문이다. `--count`로 여러 번 보내면 같은 cmd_id로 재전송한다.
- 관절 수는 검사하지 않는다. 9개 이상을 주면 노드가 디코딩에서 버린다.

### 노드의 패킷 검사 확인

노드는 받은 데이터그램을 결과별로 세어, 바뀌면 시리얼로 출력한다 (`[control] 누적 ok=... bad_crc=...`). 아래처럼 보내면 해당 카운터가 늘어야 한다.

| 보내는 명령 | 늘어나는 카운터 |
|---|---|
| `heartbeat` | `ok` (패킷 내용도 한 줄 출력) |
| `heartbeat --robot-id 2` | `wrong_robot` |
| `heartbeat --protocol-version 2` | `bad_version` |
| `heartbeat --bad-crc` | `bad_crc` |
| `move-to 1 2 3 4 5 6 7 8 9` | `decode_failed` (관절 상한 8개 초과) |
