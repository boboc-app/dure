# tools

PC에서 쓰는 Python 스크립트. `protocol/`의 `.proto`는 스크립트가 실행할 때 컴파일하므로, 생성 코드를 따로 만들거나 커밋하지 않는다.
노드 UDP 패킷을 만들고 푸는 코드는 `node_packet.py`에 있고, 아래 스크립트들이 함께 쓴다.

## 준비

저장소 루트에서:

```bash
python3 -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
pip install -r tools/requirements.txt
```

## send_node_packet.py

[노드 UDP 프로토콜](../protocol/node-udp/) 테스트 패킷을 로봇 노드로 보낸다. Envelope에 CRC-32를 붙여 보내고, 보낸 내용을 한 줄씩 출력한다.

> 로봇팔 펌웨어는 지금 관절을 시리얼 명령으로 구동하는 단계라 제어 채널을 열지 않는다. 그동안은 [가상 로봇 노드](#virtual_nodepy)로 보내 볼 수 있다.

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

## virtual_node.py

로봇 노드(펌웨어) 자리에 서는 가상 로봇 노드. 실물 없이 [제어 서버](../servers/control-server/)의 노드 링크를 띄워 볼 때 쓴다. 지금은 제어 서버의 [단계](../servers/control-server/#단계) 5까지에 필요한 만큼만 한다.

- 받은 데이터그램을 펌웨어와 같은 순서로 검사하고(길이 → CRC-32 → 디코딩 → `version` → `robot_id` → 방향), 받은 것은 메시지별로, 버린 것은 사유별로 세어 바뀌면 1초마다 출력한다
- 유효한 패킷을 받으면 그 출발 주소로 State를 주기적으로 보낸다. 처음 위치는 관절 순서대로 0.1, 0.2, ... rad이고 `safety_state`는 IDLE이다. 온도는 25로 고정이다
- MoveTo와 StreamSetpoint를 받으면 지금 위치에서 목표까지 `duration_ms`에 걸쳐 곧게 움직이고 ACTIVE가 된다. 새로 온 것이 진행 중이던 것을 대체한다
- MoveTo의 진행은 State의 `cmd_id`와 `cmd_status`로 알린다: RUNNING, 다 가면 DONE, 도중에 StreamSetpoint가 오면 PREEMPTED, 비상정지가 걸리면 FAILED
- StreamSetpoint는 관절 수가 다르거나 ESTOP 중이면 무시하고 사유별로 센다 (`무시 joint_count=...`). MoveTo에는 그럴 때 INVALID·REJECTED로 답한다
- EStop을 받으면 그 자리에 멈추고 `safety_state`를 ESTOP으로 고정한다
- Command를 받으면 적용하고 Ack를 보낸다. ESTOP_RELEASE는 ESTOP을 풀어 IDLE로 돌린다. 토크는 흉내 내지 않아서 TORQUE_ON·OFF에는 OK만 답한다. 모르는 종류에는 INVALID로 답한다
- 같은 cmd_id의 MoveTo·Command가 또 오면 재전송으로 보고, 다시 적용하지 않고 기억해 둔 Ack만 다시 보낸다 (마지막 cmd_id 하나만 기억한다)
- 관절 한계, 속도 제한, 통신이 끊겼을 때의 TIMEOUT, FAULT는 흉내 내지 않는다

```bash
python tools/virtual_node.py [옵션]
```

| 옵션 | 기본값 | |
|---|---|---|
| `--port` | 47000 | 받을 UDP 포트 (임시값) |
| `--robot-id` | 1 | 이 노드의 robot_id. 다른 값으로 온 패킷은 버린다 |
| `--joints` | 6 | 관절 수 (1 ~ 8) |
| `--state-hz` | 50 | State를 보내는 주기 (임시값) |

노드 링크와 붙이는 방법은 [제어 서버의 빌드와 실행](../servers/control-server/#빌드와-실행)에 있다. 송신기만으로도 확인할 수 있다.

```bash
python tools/virtual_node.py                                        # 터미널 1
python tools/send_node_packet.py 127.0.0.1 heartbeat                # 터미널 2
python tools/send_node_packet.py 127.0.0.1 heartbeat --bad-crc
python tools/send_node_packet.py 127.0.0.1 estop
python tools/send_node_packet.py 127.0.0.1 command estop-release --count 3    # 같은 cmd_id로 3번
```

송신기는 실행할 때마다 다른 포트에서 보내므로 "제어 서버 ..." 줄이 그때마다 찍힌다 (아래에서는 뺐다).

```
[virtual] robot_id=1, 관절 6개, UDP 47000번 포트에서 수신
[virtual] EStop을 받았다 → ESTOP 고정
[virtual] Command COMMAND_KIND_ESTOP_RELEASE (cmd_id=1495276257) → ACK_RESULT_OK: ESTOP을 풀었다
[virtual] 받음 heartbeat=1 estop=1 command=3 | 버림 bad_crc=1 | 보냄 state=26 ack=3
```

로봇 여러 대를 흉내 낼 때는 포트와 `--robot-id`를 달리해 여러 개 띄운다.
