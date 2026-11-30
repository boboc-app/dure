# 로봇팔 노드 펌웨어

ESP32-S3 N16R8용 PlatformIO(Arduino) 프로젝트. 지금은 WiFi에 접속해 [노드 UDP 프로토콜](../../../protocol/node-udp/) 패킷을 받고, 받은 내용을 시리얼로 출력하는 데까지 구현했다.

## 준비

```bash
cp src/secrets.example.h src/secrets.h   # WiFi SSID·비밀번호를 채운다 (커밋되지 않음)
```

## 빌드·업로드

```bash
pio run                  # 빌드 (protocol/node-udp/node.proto에서 nanopb 코드를 생성)
pio run -t upload        # 업로드
pio device monitor       # 시리얼 출력 (115200)
```

- 시리얼은 보드의 UART 쪽 USB 포트(보통 "COM" 또는 "UART" 표기)로 나온다. 네이티브 USB 포트에 꽂으면 출력이 보이지 않는다.
- robot_id 기본값은 1이다. 다른 로봇에 올릴 때는 빌드 플래그로 바꾼다.

```bash
PLATFORMIO_BUILD_FLAGS=-DDURE_ROBOT_ID=2 pio run -t upload
```

## 설정값 (`src/config.h`)

| 항목 | 값 | 비고 |
|---|---|---|
| UDP 수신 포트 | 47000 | 임시값. 프로토콜 문서에서 아직 정하지 않았다 |
| WiFi 직접 재접속 간격 | 10초 | 코어의 자동 재접속이 포기하는 경우를 보충 |

## 구조

| 파일 | 하는 일 |
|---|---|
| `wifi_link` | `WifiLink`: STA 접속, 모뎀 절전 끄기, 끊김 기록과 재접속 |
| `node_udp` | `NodeUdp`: `WifiLink` 위에서 UDP 소켓을 열고, 받은 데이터그램 중 유효한 패킷만 넘김 |
| `node_packet` | 데이터그램 해석. 아두이노에 의존하지 않는다 |
| `main.cpp` | 위를 묶고, 받은 패킷과 결과별 누적 수를 출력 |

`wifi_link`, `node_udp`, `node_packet`은 로봇 종류와 무관하다. 두 번째 로봇 종류를 붙일 때 `robots/common/`으로 옮긴다.

### 수신 처리 순서

1. 길이 확인 (4 ~ 223바이트)
2. CRC-32 확인
3. Protobuf 디코딩 (반복 필드가 8개를 넘으면 실패)
4. `version` = 1, `robot_id` = 이 노드
5. 제어 서버 → 노드 방향의 메시지인지 (State, Ack, body 없음은 버림)

하나라도 어긋나면 버리고 사유별로 센다. 누적 수가 바뀌면 5초마다 시리얼로 출력한다.

## 아직 하지 않은 것

- seq 처리: 오래된 Stream 패킷 버리기. 송신 측 재시작 시 처리를 정한 뒤 넣는다
- State·Ack 송신 (회신 주소 결정 방식 미정)
- 안전 상태(IDLE/ACTIVE/TIMEOUT/ESTOP/FAULT)와 명령 타임아웃
- 서보 구동
