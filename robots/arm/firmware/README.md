# 로봇팔 노드 펌웨어

ESP32-S3 N16R8용 PlatformIO(Arduino) 프로젝트. 지금은 WiFi에 접속해 [노드 UDP 프로토콜](../../../protocol/node-udp/) 패킷을 받고, 받은 내용을 시리얼로 출력하는 데까지 구현했다. 네트워크 코드는 공통 라이브러리 [`robots/common/firmware/network`](../../common/firmware/network/)에 있다.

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
| robot_id | 1 | 빌드 플래그 `DURE_ROBOT_ID`로 덮어쓴다 |
| UDP 수신 포트 | 47000 | 임시값. 프로토콜 문서에서 아직 정하지 않았다 |

## 구조

| 파일 | 하는 일 |
|---|---|
| `main.cpp` | `WifiLink`·`NodeUdp`를 묶고, 받은 패킷과 결과별 누적 수(바뀌었을 때만, 5초마다)를 출력 |
| `config.h` | 로봇별 설정값 |
| `secrets.example.h` | WiFi 접속 정보 견본 |

## 아직 하지 않은 것

- 안전 상태(IDLE/ACTIVE/TIMEOUT/ESTOP/FAULT)와 명령 타임아웃
- 서보 구동
