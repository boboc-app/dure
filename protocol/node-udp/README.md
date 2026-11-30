# 노드 UDP 프로토콜 (제어 서버 ↔ 로봇 노드)

2026-11-27 설계 세션에서 정한 초안. 단일 출처는 [`node.proto`](node.proto)이고, 이 문서는 그 초안과 함께 정한 규칙을 기록한다.

## 패킷 구조

```
UDP 데이터그램 1개 = [Envelope 인코딩 바이트][CRC-32, 4바이트 little-endian]
```

- 직렬화: Protobuf (노드는 nanopb, 제어 서버와 tools는 공식 protoc 출력)
- 길이: 가변이지만 모든 반복 필드에 상한을 두어 최대 길이가 정해진다 (정적 버퍼)
  - nanopb 기준 `Envelope` 최대 219바이트 → CRC 포함 데이터그램 최대 223바이트
- CRC: Python `zlib.crc32`와 같은 표준 CRC-32. 수신 측은 CRC를 먼저 확인한 뒤 디코딩한다
- UDP가 메시지 경계를 보존하므로 별도의 시작/종료 구분자는 두지 않는다

`node.options`는 nanopb 전용 반복 필드 상한(`max_count:8`)이다.

## 전송 규칙 (메시지 타입 → 부류, 코드의 매핑 표로 관리)

| 부류 | 메시지 | 처리 |
|---|---|---|
| Stream | StreamSetpoint, Heartbeat, State | Ack 없음. 오래된 seq는 버림 |
| Reliable | MoveTo, Command (응답: Ack) | Ack가 올 때까지 재전송. 노드는 cmd_id로 중복을 걸러 재적용하지 않고, 기억해 둔 Ack만 다시 보냄 |
| EStop | EStop | 여러 번 연달아 전송. 노드는 정지 상태로 고정. 해제는 Command(ESTOP_RELEASE)만 |

## 노드 동작 규칙

- MoveTo와 StreamSetpoint는 노드 안에서 같은 보간기로 들어간다. 어느 쪽이든 새로 오면 진행 중인 것을 대체하고, 현재 위치에서 다시 보간한다.
- MoveTo 도중 StreamSetpoint가 오면 그 MoveTo는 PREEMPTED로 보고한다.
- 유효한 패킷이 오면 타임아웃을 갱신한다. 끊기면 TIMEOUT으로 들어가 현재 위치를 유지한다.
- 목표 도달 여부의 최종 판단은 제어 서버가 State를 보고 한다. 별도의 "도달" 메시지는 없다.
- 관절 한계 클램프와 속도 제한은 어떤 명령이 오든 노드가 적용한다.

## 아직 정하지 않은 것

- 위치 단위(rad)와 loads 정규화 방식 확정
- 송신 측이 재시작해 seq가 처음으로 돌아갔을 때의 처리
- 봉투 + CRC 테스트 벡터
- 노드 UDP 포트, State 주기, 명령 타임아웃 값
- 노드가 State·Ack를 보낼 주소를 정하는 방식
- 상태별 토크 처리: IDLE에서 토크를 켜는 조건, ESTOP 중 토크 유지 여부, FAULT 해제 방법
- INVALID와 클램프의 경계 (한계를 벗어난 값을 거부할지 클램프할지)
