# 노드 UDP 프로토콜 (제어 서버 ↔ 로봇 노드)

2026-11-27 설계 세션에서 정한 초안. 단일 출처는 [`node.proto`](node.proto)이고, 이 문서는 그 초안과 함께 정한 규칙을 기록한다.

## 패킷 구조

```
UDP 데이터그램 1개 = [Envelope 인코딩 바이트][CRC-32, 4바이트 little-endian]
```

- 직렬화: Protobuf (노드는 nanopb, 제어 서버와 tools는 공식 protoc 출력)
- 길이: 가변이지만 모든 반복 필드에 상한을 두어 최대 길이가 정해진다 (정적 버퍼)
  - nanopb 기준 `Envelope` 최대 219바이트 → CRC 포함 데이터그램 최대 **223바이트**
- CRC: Python `zlib.crc32`와 같은 표준 CRC-32 (reflected, poly `0xEDB88320`, init/xorout `0xFFFFFFFF`). 수신 측은 CRC를 먼저 확인한 뒤 디코딩한다
- UDP가 메시지 경계를 보존하므로 별도의 시작/종료 구분자는 두지 않는다

## 파일

| 파일 | 내용 |
|---|---|
| `node.proto` | 메시지 정의 (패키지 `dure.node.v1`) |
| `node.options` | nanopb 전용 반복 필드 상한 (`max_count:8`) |
| `test-vectors/` | 봉투 + CRC 테스트 벡터 (미정) |

## 전송 규칙 (메시지 타입 → 부류, 코드의 매핑 표로 관리)

| 부류 | 메시지 | 처리 |
|---|---|---|
| Stream | StreamSetpoint, Heartbeat, State | Ack 없음. 오래된 seq는 버림 |
| Reliable | MoveTo, Command (응답: Ack) | Ack가 올 때까지 재전송. 노드는 cmd_id로 중복을 걸러 재적용하지 않고, 기억해 둔 Ack만 다시 보냄 |
| EStop | EStop | 여러 번 연달아 전송. 노드는 정지 상태로 고정. 해제는 Command(ESTOP_RELEASE)만 |

매핑 표 구현 위치

- Python: `tools/dure_tools/node_udp/codec.py` (`DELIVERY`)
- 펌웨어: `robots/common/firmware/src/dure/node_protocol.cpp` (`deliveryOf`)
- 제어 서버: `servers/control-server/dure_node_link/src/codec.cpp` (`deliveryOf`)

## 노드 동작 규칙

- MoveTo와 StreamSetpoint는 노드 안에서 같은 보간기로 들어간다. 어느 쪽이든 새로 오면 진행 중인 것을 대체하고, 현재 위치에서 다시 보간한다.
- MoveTo 도중 StreamSetpoint가 오면 그 MoveTo는 PREEMPTED로 보고한다.
- 유효한 패킷이 오면 타임아웃을 갱신한다. 끊기면 TIMEOUT으로 들어가 현재 위치를 유지한다.
- 목표 도달 여부의 최종 판단은 제어 서버가 State를 보고 한다. 별도의 "도달" 메시지는 없다.
- 관절 한계 클램프와 속도 제한은 어떤 명령이 오든 노드가 적용한다.

## 스켈레톤에서 임시로 정한 것

설계 세션에서 정하지 않았지만 코드를 돌리려고 임시로 둔 값과 해석이다. 확정되면 위 본문으로 옮긴다.

| 항목 | 임시 값·해석 | 위치 |
|---|---|---|
| 노드 UDP 포트 | `47100` (가상 로봇 N대는 `47100 + i`) | `tools`, 펌웨어 `node_config.h` |
| 응답 주소 | 노드는 마지막으로 유효한 패킷을 보낸 주소로 State·Ack를 보낸다 | 가상 로봇, 펌웨어 |
| State 주기 | 50 Hz (20 ms) | 가상 로봇, 펌웨어 |
| 명령 타임아웃 | 마지막 유효 패킷 후 300 ms | 가상 로봇, 펌웨어 |
| Heartbeat 주기 (제어 측) | 100 ms | `tools` CLI |
| Reliable 재전송 | 50 ms 간격, 최대 10회 | `tools` CLI |
| IDLE와 토크 | IDLE ⇔ 토크 꺼짐. 부팅 시 토크를 끈다. IDLE에서 MoveTo는 REJECTED, StreamSetpoint는 무시 | 가상 로봇, 펌웨어 |
| IDLE → ACTIVE | `TORQUE_ON`을 받으면 지금 위치를 목표로 잡고 토크를 켠 뒤 ACTIVE | 가상 로봇, 펌웨어 |
| TORQUE_OFF | 진행 중인 동작을 멈추고 토크를 끈다. ACTIVE·FAULT → IDLE, ESTOP은 유지 | 가상 로봇, 펌웨어 |
| TIMEOUT | ACTIVE에서만 들어간다 (IDLE·ESTOP·FAULT는 그대로). 실제 위치에서 버틴다 | 가상 로봇, 펌웨어 |
| TIMEOUT 복귀 | TIMEOUT 중 유효 패킷이 오면 ACTIVE로 돌아온다. 이때 목표는 현재 위치 유지 | 가상 로봇, 펌웨어 |
| ESTOP 동작 | 그 자리에서 정지. 토크는 진입 당시 그대로 (켜져 있었으면 위치 유지). ESTOP 중 TORQUE_OFF만 허용, TORQUE_ON·MoveTo는 REJECTED | 가상 로봇, 펌웨어 |
| ESTOP_RELEASE 후 상태 | 토크가 켜져 있으면 ACTIVE(현재 위치 유지), 꺼져 있으면 IDLE. ESTOP이 아닐 때는 OK(변화 없음) | 가상 로봇, 펌웨어 |
| FAULT | 서보 상태 에러의 과부하·과열 비트로 판단. 토크를 끈다. `TORQUE_OFF`로 확인하면 IDLE | 펌웨어 (가상 로봇은 `inject_fault`) |
| 중단된 MoveTo | ESTOP·TIMEOUT·FAULT·TORQUE_OFF로 멈추면 FAILED | 가상 로봇, 펌웨어 |
| INVALID 기준 | 관절 수 불일치, NaN·무한대, `cmd_id == 0`. 한계를 벗어난 유한값은 INVALID가 아니라 클램프 | 가상 로봇, 펌웨어 |
| 속도 제한 | 가장 느린 관절에 맞춰 보간 시간을 늘린다 (동시 도착 유지). 보간은 선형 | 가상 로봇, 펌웨어 |
| cmd_id 중복 판단 | 최근 Ack 8개를 기억해 같은 cmd_id면 그 Ack를 다시 보냄. 그보다 오래된 cmd_id는 무시 | 가상 로봇, 펌웨어 |
| 피어 변경 | 응답 주소가 바뀌면 seq·cmd_id 추적을 초기화한다 (CLI를 다시 실행해도 cmd_id 1부터 쓸 수 있게). 그래서 한 로봇에 제어 측은 하나만 붙인다 | 가상 로봇, 펌웨어 |
| `robot_id` 불일치 | 버린다 | 가상 로봇, 펌웨어 |
| 버전 불일치 | 버린다 (`version != 1`) | 가상 로봇, 펌웨어 |
| seq 비교 | 32비트 랩어라운드를 고려한 비교 (`(int32)(seq - last) > 0`). Stream만 오래된 seq를 버림 | 가상 로봇, 펌웨어 |
| servo_errors 비트 | 하위 8비트 = STS 상태 패킷 에러 비트, bit 8 = 서보 무응답 (노드가 정함) | 펌웨어 |

## 아직 정하지 않은 것

- 위치 단위(rad)와 loads 정규화 방식 확정
- 송신 측이 재시작해 seq가 처음으로 돌아갔을 때의 처리
- 봉투 + CRC 테스트 벡터 (`test-vectors/`)
