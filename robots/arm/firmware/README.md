# 로봇팔 노드 펌웨어

ESP32-S3 N16R8용 PlatformIO(Arduino) 프로젝트. 지금은 WiFi에 접속해 [노드 UDP 프로토콜](../../../protocol/node-udp/) 패킷을 받고, 받은 명령으로 **서보 1개**를 구동하는 데까지 구현했다. 팔 전체(관절 6개)로 넓히기 전에 서보 하나로 구동을 확인하는 단계다. 설정·네트워크·서보 코드는 공통 라이브러리 [`config`](../../common/firmware/config/), [`network`](../../common/firmware/network/), [`servo`](../../common/firmware/servo/)에 있다.

## 배선

서보 어댑터는 [Waveshare Bus Servo Adapter (A)](https://www.waveshare.com/wiki/Bus_Servo_Adapter_(A))다. ESP32를 어댑터의 UART 헤더에 잇는다.

| ESP32-S3 | 어댑터 UART 헤더 |
|---|---|
| GPIO17 (UART1 TX) | TXD |
| GPIO18 (UART1 RX) | RXD |
| GND | GND |

- **같은 이름끼리 잇는다** (TX→TXD, RX→RXD). 어댑터의 핀 이름이 호스트 기준이기 때문이다. 회로도에서 TXD는 버스 구동 회로의 입력, RXD는 수신 회로의 출력이고, Waveshare 문서도 "RX-RX, TX-TX"로 잇게 한다
- **점퍼는 A**(UART 헤더)에 둔다. B는 어댑터의 USB(CH343)로 PC에서 서보를 다룰 때 쓴다
- UART 헤더에는 전원 핀이 없다. ESP32 전원은 따로 넣고, **GND는 꼭 잇는다**
- 어댑터의 논리 회로(3.3V)는 DC 입력이나 어댑터 USB에서 전원을 받는다. 어댑터 USB를 꽂지 않았다면 서보 전원을 넣어야 통신도 된다
- DC 입력은 서보 커넥터로 그대로 나가므로 서보 전압에 맞춘다 (Waveshare 기준 9~12.6V, 5~8.4V도 된다)
- 논리 레벨이 3.3V라 ESP32에 바로 이어도 된다

핀은 `src/main.cpp`의 `kServoTxPin`·`kServoRxPin`이다.

## 설정 파일

robot_id, WiFi 접속 정보, 포트, 서보 보정값은 펌웨어가 아니라 보드에 올린 설정 파일에서 읽는다. 펌웨어는 모든 로봇팔이 같고, 로봇마다 설정 파일만 다르게 올린다.

```bash
mkdir -p data && cp config.example.ini data/config.ini   # 값을 채운다 (커밋되지 않음)
pio run -t uploadfs                                       # 설정 파일을 보드에 올린다
```

설정을 바꿀 때는 `uploadfs`만 다시 하면 된다. `[node]`·`[wifi]`·`[control]` 키는 [`network` README](../../common/firmware/network/#설정-configini)에, `[servo]`는 [`servo` README](../../common/firmware/servo/#설정-configini)에 있고, `[joint]`는 아래와 같다.

| 키 | 값 |
|---|---|
| `servo.id` | 구동할 서보 ID (0~253). 없거나 틀리면 서보를 쓰지 않는다 |
| `joint.zero` | 0 rad인 서보 위치 [스텝] |
| `joint.min`, `joint.max` | 이동 한계 [스텝]. 서보의 위치 범위(STS 계열 0~4095) 안이고 `min ≤ zero ≤ max`, `min < max` |

`zero`·`min`·`max`가 없거나 틀리면 서보 상태는 읽지만 토크를 켜지 않는다. 서보를 손으로 돌리면서 시리얼에 찍히는 `raw` 값을 보고 채운다. 팔에 달지 않은 서보라면 `zero = 2048`, `min = 1024`, `max = 3072`(±90°)처럼 줘도 된다.

- STS 계열은 위치 모드에서 0~4095만 쓴다. 이동 범위가 0과 4095 사이의 경계를 넘으면 안 된다
- 관절 각도 [rad] = (서보 위치 - zero) × 2π / 서보의 한 바퀴 스텝 수(STS 계열 4096)

## 빌드·업로드

```bash
pio run                  # 빌드 (protocol/node-udp/node.proto에서 nanopb 코드를 생성)
pio run -t upload        # 펌웨어 업로드
pio device monitor       # 시리얼 출력 (115200)
```

- 처음에는 `upload`와 `uploadfs`를 둘 다 해야 한다. 설정 파일이 없으면 부팅은 하지만 제어 채널이 열리지 않고 서보도 쓰지 않으며, 시리얼에 이유를 출력한다.
- 시리얼은 보드의 UART 쪽 USB 포트(보통 "COM" 또는 "UART" 표기)로 나온다. 네이티브 USB 포트에 꽂으면 출력이 보이지 않는다.

## 동작 확인

### 서보 통신

부팅하면 `[servo] STS id=1: 모델 번호 777, 토크 꺼짐`처럼 서보를 확인한 결과가 나오고, 이후 1초마다 상태가 찍힌다.

```
[joint] torque=off raw=2051 rad=0.002 load=0.00 temp=28 volt=12.1 status=0x00 | servo id=1 ok=120 timeout=0 corrupt=0 bad_request=0
```

- `응답 없음 (timeout)`이면 배선(같은 이름끼리 이었는지, 점퍼 A, GND), 서보 전원(어댑터 논리 회로도 여기서 전원을 받는다), `servo.id`를 본다
- 모델 번호는 확인용이다. STS3215는 777이고, ST3215가 어떤 값을 보내는지는 보드에서 확인한다
- `status`는 서보 상태 비트다 (bit0 전압, bit1 각도 센서, bit2 과열, bit3 과전류, bit5 과부하)

### 제어 채널과 구동

WiFi에 붙으면 시리얼에 `[wifi] 연결됨 IP=...`가 나온다. 같은 네트워크의 PC에서 [테스트 패킷 송신기](../../../tools/)로 보낸다 (저장소 루트에서). 관절이 1개라 목표값도 1개다.

```bash
python tools/send_node_packet.py 192.168.0.42 heartbeat
python tools/send_node_packet.py 192.168.0.42 command torque-on
python tools/send_node_packet.py 192.168.0.42 move-to 0.5 --duration-ms 1000
python tools/send_node_packet.py 192.168.0.42 stream 0.2 --count 0 --interval-ms 33
python tools/send_node_packet.py 192.168.0.42 estop --count 5 --interval-ms 10
python tools/send_node_packet.py 192.168.0.42 command estop-release
python tools/send_node_packet.py 192.168.0.42 command torque-off
```

받은 패킷은 `[control] ... seq=1 Heartbeat`처럼, Reliable 명령의 처리 결과는 `[node] cmd_id=... → ok`처럼 찍힌다 (Ack는 아직 보내지 않는다).

- 패킷 줄 없이 누적 수만 늘면, 늘어난 카운터가 버린 이유다. 예를 들어 송신기의 `--robot-id`가 설정 파일의 `node.robot_id`와 다르면 `wrong_robot`이 는다.
- 아무것도 안 찍히면 IP, 그리고 송신기의 `--port`가 설정 파일의 `control.port`와 같은지 본다.

## 노드 동작

프로토콜의 [노드 동작 규칙](../../../protocol/node-udp/#노드-동작-규칙)을 따르고, 프로토콜에서 아직 정하지 않은 부분은 아래처럼 임시로 정했다.

- 토크는 `Command`(TORQUE_ON/OFF)로만 켜고 끈다. 부팅 때는 서보의 토크 상태를 건드리지 않는다
- 토크를 켤 때는 지금 위치를 목표로 쓴 것을 확인한 뒤 켠다. 서보에 남은 이전 목표로 튀지 않게 하기 위해서다
- 토크가 꺼져 있으면 `MoveTo`·`StreamSetpoint`는 REJECTED
- `MoveTo`와 `StreamSetpoint`는 같은 보간기로 들어간다. 지금 지령 위치에서 목표까지 `duration_ms` 동안 선형 보간하고, 제어 주기(10ms)마다 서보에 목표를 쓴다
- 한계를 벗어난 목표는 클램프한다. 목표값 개수가 1이 아니거나 NaN·무한대면 INVALID
- 지령 위치는 3 rad/s보다 빨리 바뀌지 않는다 (임시값)
- `EStop`: 토크는 유지한 채 지금 지령 위치에서 멈추고, `ESTOP_RELEASE`까지 토크 켜기와 이동 명령을 거부한다
- `cmd_id`는 마지막 하나만 기억해, 같은 값이 다시 오면 재전송으로 보고 적용하지 않는다. 0은 INVALID

## 구조

| 파일 | 하는 일 |
|---|---|
| `src/main.cpp` | 채널·서보 init, 받은 패킷을 명령으로 처리, 출력 (패킷, 명령 결과, 서보 상태 1초마다, 결과별 누적 수는 바뀌었을 때만 5초마다) |
| `src/joint.{h,cpp}` | `Joint`: 서보 1개를 관절 각도로 구동 (보정값, 보간, 클램프, 속도 제한, 토크). 서보는 `PositionServo` 인터페이스로만 다룬다 |

서보 종류를 바꿀 때는 `main.cpp`에서 `StsServo` 대신 다른 `PositionServo` 구현을 만든다. 방법은 [`servo` README](../../common/firmware/servo/#다른-서보-붙이기)에 있다.
| `config.example.ini` | 설정 파일 견본 |

## 아직 하지 않은 것

- 팔 전체(관절 6개) 구동. 서보 버스의 sync read/write도 이때 넣는다
- 안전 상태(IDLE/ACTIVE/TIMEOUT/ESTOP/FAULT)와 명령 타임아웃
- State·Ack 송신
