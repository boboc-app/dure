# 로봇팔 노드 펌웨어

ESP32-S3 N16R8용 PlatformIO(Arduino) 프로젝트. 지금은 WiFi에 접속해 [노드 UDP 프로토콜](../../../protocol/node-udp/) 패킷을 받고, 받은 내용을 시리얼로 출력하는 데까지 구현했다. 설정과 네트워크 코드는 공통 라이브러리 [`config`](../../common/firmware/config/), [`network`](../../common/firmware/network/)에 있다.

## 설정 파일

robot_id, WiFi 접속 정보, 포트는 펌웨어가 아니라 보드에 올린 설정 파일에서 읽는다. 펌웨어는 모든 로봇팔이 같고, 로봇마다 설정 파일만 다르게 올린다.

```bash
mkdir -p data && cp config.example.ini data/config.ini   # 값을 채운다 (커밋되지 않음)
pio run -t uploadfs                                       # 설정 파일을 보드에 올린다
```

설정을 바꿀 때는 `uploadfs`만 다시 하면 된다. 키와 값의 범위는 [`network` README](../../common/firmware/network/#설정-configini)에 있다.

## 빌드·업로드

```bash
pio run                  # 빌드 (protocol/node-udp/node.proto에서 nanopb 코드를 생성)
pio run -t upload        # 펌웨어 업로드
pio device monitor       # 시리얼 출력 (115200)
```

- 처음에는 `upload`와 `uploadfs`를 둘 다 해야 한다. 설정 파일이 없으면 부팅은 하지만 제어 채널이 열리지 않고, 시리얼에 이유를 출력한다.
- 시리얼은 보드의 UART 쪽 USB 포트(보통 "COM" 또는 "UART" 표기)로 나온다. 네이티브 USB 포트에 꽂으면 출력이 보이지 않는다.

## 동작 확인

WiFi에 붙으면 시리얼에 `[wifi] 연결됨 IP=...`가 나온다. 같은 네트워크의 PC에서 [테스트 패킷 송신기](../../../tools/)로 보내 본다 (저장소 루트에서).

```bash
python tools/send_node_packet.py 192.168.0.42 heartbeat
```

시리얼에 `[control] ... seq=1 Heartbeat`와 결과별 누적 수가 찍히면 된다.

- 패킷 줄 없이 누적 수만 늘면, 늘어난 카운터가 버린 이유다. 예를 들어 송신기의 `--robot-id`가 설정 파일의 `node.robot_id`와 다르면 `wrong_robot`이 는다.
- 아무것도 안 찍히면 IP, 그리고 송신기의 `--port`가 설정 파일의 `control.port`와 같은지 본다.

## 구조

| 파일 | 하는 일 |
|---|---|
| `src/main.cpp` | 제어 채널을 init하고, 받은 패킷과 결과별 누적 수(바뀌었을 때만, 5초마다)를 출력 |
| `config.example.ini` | 설정 파일 견본 |

## 아직 하지 않은 것

- 안전 상태(IDLE/ACTIVE/TIMEOUT/ESTOP/FAULT)와 명령 타임아웃
- 서보 구동
