# 로봇팔 노드 펌웨어

ESP32-S3 N16R8용 PlatformIO(Arduino) 프로젝트. 지금은 **관절(서보) 여러 개**를 시리얼 명령으로 구동하는 단계다. 관절 수와 관절마다의 서보 ID·보정값은 설정 파일로 정한다. 제어 채널(WiFi·[노드 UDP 프로토콜](../../../protocol/node-udp/))은 관절 구동을 확인한 뒤 다시 붙인다. 설정·서보 코드는 공통 라이브러리 [`config`](../../common/firmware/config/), [`servo`](../../common/firmware/servo/)에 있다.

펌웨어는 두 가지다. 로봇팔 노드 펌웨어(env `arm`)가 로봇을 움직이고, 서보 ID 설정 펌웨어(env `servo-setup`)는 조립 전에 서보마다 ID를 정할 때만 올린다 ([서보 ID 정하기](#서보-id-정하기)).

## 배선

서보 어댑터는 [Waveshare Bus Servo Adapter (A)](https://www.waveshare.com/wiki/Bus_Servo_Adapter_(A))다. ESP32를 어댑터의 UART 헤더에 잇는다.

| ESP32-S3 | 어댑터 UART 헤더 |
|---|---|
| GPIO20 (UART1 TX) | TXD |
| GPIO19 (UART1 RX) | RXD |
| GND | GND |

- **같은 이름끼리 잇는다** (TX→TXD, RX→RXD). 어댑터의 핀 이름이 호스트 기준이기 때문이다. 회로도에서 TXD는 버스 구동 회로의 입력, RXD는 수신 회로의 출력이고, Waveshare 문서도 "RX-RX, TX-TX"로 잇게 한다
- **점퍼는 A**(UART 헤더)에 둔다. B는 어댑터의 USB(CH343)로 PC에서 서보를 다룰 때 쓴다
- UART 헤더에는 전원 핀이 없다. ESP32 전원은 따로 넣고, **GND는 꼭 잇는다**
- 어댑터의 논리 회로(3.3V)는 DC 입력이나 어댑터 USB에서 전원을 받는다. 어댑터 USB를 꽂지 않았다면 서보 전원을 넣어야 통신도 된다
- DC 입력은 서보 커넥터로 그대로 나가므로 서보 전압에 맞춘다 (Waveshare 기준 9~12.6V, 5~8.4V도 된다)
- 논리 레벨이 3.3V라 ESP32에 바로 이어도 된다
- GPIO19·20은 네이티브 USB(D-·D+) 핀이다. 펌웨어가 UART로 잡으면 네이티브 USB가 꺼지므로, 서보 버스를 이은 채로는 네이티브 USB 포트를 쓰지 않는다 (업로드·시리얼은 UART 포트로)

핀은 `src/service/servo_bus_wiring.h`의 `kServoTxPin`·`kServoRxPin`이다. 두 펌웨어가 같이 쓴다.

## 설정 파일

관절 수, 서보 ID, 보정값은 펌웨어가 아니라 보드에 올린 설정 파일에서 읽는다. 펌웨어는 모든 로봇팔이 같고, 로봇마다 설정 파일만 다르게 올린다.

```bash
mkdir -p data && cp config.example.ini data/config.ini   # 값을 채운다 (커밋되지 않음)
pio run -t uploadfs                                       # 설정 파일을 보드에 올린다
```

설정을 바꿀 때는 `uploadfs`만 다시 하면 된다.

```ini
[arm]
joints = 2

[joint1]
servo_id = 1
zero = 2048
min = 1024
max = 3072

[joint2]
servo_id = 2
zero = 2048
min = 1024
max = 3072
```

| 키 | 값 |
|---|---|
| `arm.joints` | 관절 수 (1 이상). 관절을 이 수만큼 만들고, n번째 관절은 `[joint<n>]` 섹션을 읽는다 (n은 1부터). 없거나 틀리면 관절을 만들지 않는다 |
| `joint<n>.servo_id` | 그 관절을 구동하는 서보의 ID (0~253). 관절끼리 달라야 한다. 명령에서 관절을 가리키는 번호이기도 하다 ([시리얼 명령](#시리얼-명령)). 없거나 틀리면 그 관절은 서보를 쓰지 않는다 ([`servo` README](../../common/firmware/servo/#설정-configini)). 서보의 ID는 서보 ID 설정 펌웨어로 정한다 ([서보 ID 정하기](#서보-id-정하기)) |
| `joint<n>.zero` | 각도가 0인 서보 위치 [스텝] |
| `joint<n>.min`, `joint<n>.max` | 이동 한계 [스텝]. 서보의 위치 범위(STS 계열 0~4095) 안이고 `min ≤ zero ≤ max`, `min < max` |

- `zero`·`min`·`max`가 없거나 틀린 관절은 상태만 읽는다. 그런 관절이 하나라도 있으면 **어느 관절도 토크를 켜지 않는다**. 서보를 손으로 돌리면서 시리얼에 찍히는 `raw` 값을 보고 채운다. 팔에 달지 않은 서보라면 `zero = 2048`, `min = 1024`, `max = 3072`(±90°)처럼 줘도 된다
- `servo_id`가 같은 관절이 있어도 토크를 켜지 않는다. 두 관절이 한 서보에 서로 다른 목표를 번갈아 쓰게 되기 때문이다
- 관절 수의 상한은 254(한 버스에서 구별되는 서보 ID 수)다. 다만 설정 파일이 항목 32개까지라([`config`](../../common/firmware/config/)), 관절마다 항목 4개를 쓰는 지금 설정으로는 관절 7개까지 담긴다
- STS 계열은 위치 모드에서 0~4095만 쓴다. 이동 범위가 0과 4095 사이의 경계를 넘으면 안 된다
- 관절 각도 = (서보 위치 - zero) × 360° / 서보의 한 바퀴 스텝 수(STS 계열 4096). 펌웨어 안에서는 라디안으로 다룬다

## 빌드·업로드

| env | 펌웨어 | 소스 |
|---|---|---|
| `arm` (기본) | 로봇팔 노드 | `src/main.cpp` |
| `servo-setup` | 서보 ID 설정 | `src/setup/main.cpp` |

```bash
pio run                  # 빌드 (기본 env arm)
pio run -t upload        # 펌웨어 업로드
pio device monitor       # 시리얼 출력·명령 입력 (115200)
```

- 다른 env는 `-e servo-setup`처럼 붙인다. `-e` 없이 하면 기본 env(`arm`)만 빌드하고 올린다
- 두 env는 보드 설정과 파티션 표를 같이 쓴다. 그래서 다른 펌웨어를 올려도 보드에 올린 설정 파일은 남는다
- 처음에는 `upload`와 `uploadfs`를 둘 다 해야 한다. 설정 파일이 없으면 부팅은 하지만 서보를 쓰지 않고, 시리얼에 이유를 출력한다.
- 시리얼은 보드의 UART 쪽 USB 포트(보통 "COM" 또는 "UART" 표기)로 나온다. 네이티브 USB 포트에 꽂으면 출력이 보이지 않는다.
- `platformio.ini`의 nanopb 설정(노드 UDP 프로토콜 코드 생성)은 지금 쓰지 않지만, 제어 채널을 다시 붙일 때 쓰려고 남겨 두었다.

## 서보 ID 정하기

조립 전에 서보마다 **한 번만** 한다. ID는 서보의 EEPROM에 남는다.

- 서보는 버스에서 **ID로만** 구별되고, 출하 때는 **모두 ID 1**이다
- ID가 같은 서보가 둘 이상 물려 있으면 응답이 겹치고, 그 상태로 바꾸면 **모두 같은 새 ID**로 바뀐다
- 연결 순서(몇 번째)는 ID와 상관없다. 버스는 서보의 위치를 알려 주지 않는다

### 준비

| 항목 | 내용 |
|---|---|
| 펌웨어 | 서보 ID 설정 펌웨어 (env `servo-setup`) |
| 배선 | 로봇팔 노드와 같다 ([배선](#배선)) |
| 설정 파일 | 필요 없다 |
| 정할 ID | SO-101은 관절 순서대로 1~6 |

```bash
pio run -e servo-setup -t upload   # 서보 ID 설정 펌웨어를 올린다
pio device monitor --echo          # 명령 입력 방식은 노드 펌웨어의 시리얼 명령과 같다
```

| 명령 | 하는 일 |
|---|---|
| `scan` | 버스의 서보를 모두 찾아 ID, 모델 번호, 위치 [스텝]를 출력한다 (약 0.3초). 하나도 없으면 실패 |
| `setid <옛 ID> <새 ID>` | 서보의 ID를 바꾼다 |

### 순서

> **규칙: 바꿀 ID를 가진 서보는 버스에 하나만 둔다.**
>
> 서보를 하나씩 더 이어 가며 큰 번호부터 정하면, 앞에서 정한 서보를 뺄 필요가 없다.

| 단계 | 할 일 | 입력 |
|---|---|---|
| 1 | 서보 하나만 연결한다 | `setid 1 6` |
| 2 | 서보를 하나 더 연결한다 | `setid 1 5` |
| 3 | 하나씩 더 연결하며 반복한다 | `setid 1 4` → `setid 1 3` → `setid 1 2` |
| 4 | 마지막 서보를 연결한다 | 없음 (ID 1 그대로) |
| 5 | 서보 전원을 껐다 켠다 | `scan`: ID 1~6이 모두 나오면 끝 |
| 6 | 서보에 번호를 적어 둔다 | |
| 7 | 로봇팔 노드 펌웨어를 다시 올린다 | `pio run -t upload` (env `arm`) |

```
> scan
[servo] id=1: 모델 번호 777, 위치 2048
[servo] ID 0~253 중 1개가 응답했다
[cmd] ok
> setid 1 6
[servo] ID를 바꿨다: 1 → 6. 서보 전원을 다시 넣은 뒤 scan으로 남았는지 확인한다
[cmd] ok
```

### 문제가 생기면

| 출력 | 원인 | 할 일 |
|---|---|---|
| `응답한 서보가 없다`, `응답 없음 (timeout)` | 서보가 응답하지 않는다 | 배선(같은 이름끼리, 점퍼 A, GND)과 서보 전원을 본다. 1Mbps(공장 기본값)가 아닌 서보는 찾지 못한다 |
| `응답이 깨졌다` | 같은 ID 서보가 둘 이상 물려 있을 수 있다. `setid`는 바꾸지 않는다 | 그 ID를 가진 서보를 하나만 남긴다 |
| `새 ID를 이미 쓰는 서보가 있다` | 다른 서보가 그 ID를 쓰고 있다. 바꾸지 않는다 | 다른 ID를 고르거나 그 서보를 뺀다 |
| `옛 ID(…) 그대로다` | ID 쓰기가 적용되지 않았다 | 다시 한다 |
| `모두 응답하지 않는다` | 바꾸는 도중 응답이 끊겼다 | 서보 전원을 다시 넣고 `scan`으로 확인한다 |

### 참고

- 겹친 응답이 우연히 멀쩡해 보이면 같은 ID가 둘 이상인 것을 알아채지 못한다. 그래서 위 규칙을 지킨다
- 조립한 뒤 어느 서보가 어느 ID인지 헷갈리면: 관절 하나를 손으로 돌리고 `scan` → 위치가 바뀐 ID가 그 관절이다
- ID를 바꾼 서보를 관절로 쓰려면 설정에서 그 관절의 `servo_id`도 그 ID로 맞춘다
- 바꾸는 절차와 한계: [`servo` README](../../common/firmware/servo/#id-찾기바꾸기-sts_ids)

## 동작 확인

### 서보 통신

부팅하면 관절마다 `[servo] STS id=1: 모델 번호 777, 토크 꺼짐`처럼 서보를 확인한 결과가 나오고, 그 뒤에 명령 목록이 나온다. 이후 1초마다 관절마다 한 줄씩 상태가 찍히고, 마지막 줄에 서보 버스의 통신 결과별 누적 수가 찍힌다.

```
[joint1] torque=off raw=2051 deg=0.3 load=0.00 temp=28 volt=12.1 status=0x00 | servo id=1
[joint2] torque=off raw=1500 deg=-48.2 load=0.00 temp=28 volt=12.1 status=0x00 | servo id=2
[arm] bus ok=204 timeout=0 corrupt=0 bad_request=0
```

- 줄 앞의 `[joint1]`은 설정 섹션 이름이다. 명령에서 관절을 가리키는 번호는 줄 끝의 `servo id`다
- 각도는 도로 찍힌다. `deg=`는 실제 각도이고, 토크가 켜져 있으면 `set=`(지령 각도)도 나온다. 영점·한계가 없는 관절은 `deg=`가 없다
- 서보가 응답하지 않으면 값 대신 `-`가 찍힌다
- `응답 없음 (timeout)`이면 배선(같은 이름끼리 이었는지, 점퍼 A, GND), 서보 전원(어댑터 논리 회로도 여기서 전원을 받는다), 그 관절의 `servo_id`를 본다
- 모델 번호는 확인용이다. STS3215는 777이고, ST3215가 어떤 값을 보내는지는 보드에서 확인한다
- `status`는 서보 상태 비트다 (bit0 전압, bit1 각도 센서, bit2 과열, bit3 과전류, bit5 과부하)

### 시리얼 명령

시리얼 모니터에서 한 줄씩 입력한다. 줄 끝은 CR, LF, CRLF 어느 것이든 된다. 받은 줄은 `> ...`로 되돌려 찍고, 결과는 `[cmd] ok` 또는 `[cmd] 실패`다 (실패 이유는 바로 위에 찍힌다). PlatformIO 모니터는 입력하는 글자를 보여 주지 않으니, 보면서 치려면 `pio device monitor --echo`로 연다.

관절은 **서보 ID**(설정의 `servo_id`)로 가리킨다. `on`·`off`·`stop`은 모든 관절에 적용된다.

| 명령 | 하는 일 |
|---|---|
| `on` | 모든 관절의 토크를 켠다. 관절마다 지금 위치를 목표로 쓴 뒤 켠다 |
| `off` | 모든 관절의 토크를 끈다. 영점·한계가 없어도 된다 |
| `move <서보 ID> <deg> [ms]` | 서보 ID가 그 값인 관절을 목표 각도 [deg]로 이동한다. 시간은 기본 1000ms, 최대 60000ms |
| `stop` | 모든 관절을 지금 지령 위치에서 멈춘다 |
| `demo` | 회전 예제. 토크를 켜고 서보 ID 1인 관절을 0.5 → 1.0 → -0.3 → 0 rad로 차례로 돌린다. 단계마다 도착 각도를 출력하고, 끝나면 토크를 끈다 (예제 전에 토크가 켜져 있었으면 그대로 둔다) |

```
> on
[cmd] ok
> move 1 30 1000
[cmd] ok
> move 2 -15
[cmd] ok
[joint1] torque=on set=30.0 raw=2389 deg=30.0 load=0.03 temp=29 volt=12.1 status=0x00 | servo id=1
[joint2] torque=on set=-15.0 raw=1877 deg=-15.0 load=0.02 temp=28 volt=12.1 status=0x00 | servo id=2
[arm] bus ok=972 timeout=0 corrupt=0 bad_request=0
> off
[cmd] ok
```

## 동작 규칙

- 토크는 `on`·`off`로만 켜고 끈다. 모든 관절을 함께 켜고 끄며, 부팅 때는 서보의 토크 상태를 건드리지 않는다
- `on`은 관절마다 지금 위치를 목표로 쓴 것을 확인한 뒤 토크를 켠다. 서보에 남은 이전 목표로 튀지 않게 하기 위해서다
- 구동할 수 없는 관절(서보 설정이나 영점·한계가 없다)이 있거나 `servo_id`가 겹치면 `on`은 아무것도 켜지 않는다. 켜는 도중 실패하면(서보가 응답하지 않는 등) 먼저 켠 관절까지 모두 끈다
- `off`는 모든 관절에 보낸다. 끄지 못한 관절이 있으면 실패지만 나머지 관절은 끈다
- 토크가 꺼져 있거나 그 서보 ID의 관절이 없으면 `move`는 실패한다
- `move`는 그 관절의 지금 지령 위치에서 목표까지 선형 보간한다. 다른 관절의 이동은 건드리지 않는다. 같은 관절의 새 `move`는 진행 중인 이동을 대체하고, `stop`은 모든 관절을 멈춘다
- 제어 주기(10ms)마다 관절을 차례로 돌며 서보 상태를 읽고, 토크가 켜져 있으면 목표를 쓴다
- 한계를 벗어난 목표는 클램프한다. NaN·무한대는 실패
- 지령 위치는 3 rad/s(약 172°/s)보다 빨리 바뀌지 않는다 (임시값)
- 각도 단위: 시리얼의 `move`와 상태 출력은 도다. 펌웨어 안(`Arm`·`Joint`)은 [노드 UDP 프로토콜](../../../protocol/node-udp/)과 같은 라디안이고, `demo`의 각도와 출력도 라디안이다
- `demo`도 명령으로만 시작한다. 토크는 모든 관절에 켜지고, 돌리는 것은 서보 ID 1인 관절뿐이다 (나머지는 제자리). 그 관절이 없으면 실패한다. 진행 중에 다른 명령이 오면 예제를 멈추고(지금 지령 위치에서 정지, 토크는 그대로) 그 명령을 실행한다. 예제의 서보 ID·각도·시간은 `src/main.cpp`의 `kDemoServoId`·`kDemoSteps`다

## 구조

| 파일 | 하는 일 |
|---|---|
| `platformio.ini` | env마다 펌웨어 하나 (`arm`, `servo-setup`). `build_src_filter`로 소스를 고른다 |
| `src/main.cpp` | 로봇팔 노드 (env `arm`). 시리얼 명령 처리(`move`의 도를 라디안으로 바꾼다), 회전 예제(`demo`), 상태 출력 (1초마다). `Arm`만 알고 관절·서보는 모른다 |
| `src/setup/main.cpp` | 서보 ID 설정 (env `servo-setup`). `scan`·`setid` 명령. `ServoSetup`만 안다 |
| `src/console/serial_console.{h,cpp}` | 두 `main`이 같이 쓰는 시리얼 명령 입력 (줄 읽기, 받은 줄 되돌려 출력, 정수 풀기) |
| `src/service/arm.{h,cpp}` | `Arm`: 서보 버스와 관절들을 갖는다. 설정의 관절 수만큼 관절을 만들고, 제어 주기를 돌리고, 토크를 함께 켜고 끈다. 목표는 서보 ID로 관절을 찾아 넘긴다 |
| `src/service/joint.{h,cpp}` | `Joint`: 관절 하나. 서보 1개를 관절 각도로 구동한다 (보정값, 보간, 클램프, 속도 제한, 토크). 서보를 멤버로 갖고 그 서보와의 통신을 전담한다. 버스는 `Arm`에게 받는다. 제어 코드는 서보를 `PositionServo` 인터페이스로만 다룬다 |
| `src/service/servo_setup.{h,cpp}` | `ServoSetup`: 서보 버스를 갖고 서보 ID를 찾고 바꾼다. 절차는 공통 `servo` 라이브러리의 `sts_ids`에 있다 |
| `src/service/servo_bus_wiring.h` | 서보 버스 배선 (UART1, 핀, 속도). `Arm`과 `ServoSetup`이 같이 쓴다 |
| `config.example.ini` | 설정 파일 견본 |

코드는 [설계 원칙](../../../README.md#설계-원칙)의 계층(`io`·`driver`·`service`)대로 둔다. `main`은 `service`의 `Arm`만 안다. 관절들이 나눠 쓰는 버스는 관절들을 가진 `Arm`이 만들어 넘기고, 서보는 그것을 쓰는 `Joint`가 갖는다. `console`은 `main`들이 같이 쓰는 입력 코드라 계층 밖에 둔다. 서보 종류를 바꿀 때는 `service/joint.h`의 서보 멤버(`StsServo`)를 다른 `PositionServo` 구현으로, `service/arm.h`의 버스(`StsBus`)를 그 서보의 버스로 바꾸고, `ServoSetup`의 버스와 ID 찾기·바꾸기도 그 서보에 맞춘다. 방법은 [`servo` README](../../common/firmware/servo/#다른-서보-붙이기)에 있다.

## 아직 하지 않은 것

- 제어 채널 다시 붙이기: WiFi 접속과 노드 UDP 수신([`network`](../../common/firmware/network/) 라이브러리), MoveTo·StreamSetpoint·Command·EStop 처리. 앞서 만든 처리(cmd_id 재전송 걸러내기, 비상정지 고정)는 [PR #3](https://github.com/boboc-app/dure/pull/3)의 커밋 [`f432b0b`의 `main.cpp`](https://github.com/boboc-app/dure/blob/f432b0bf5883dac744eff4de42c9520e18a135d5/robots/arm/firmware/src/main.cpp)에 있다 (스쿼시 병합이라 `main` 이력에는 없다). 프로토콜의 `targets`는 관절 순서대로인 배열이고 `Arm`은 관절을 서보 ID로 가리키므로, 배열의 자리와 서보 ID를 맞추는 방법도 이때 정한다
- 안전 상태(IDLE/ACTIVE/TIMEOUT/ESTOP/FAULT)와 명령 타임아웃, State·Ack 송신
- 서보 ID별 상수: 팔을 조립하면 관절마다 서보 ID를 상수로 정해 두고 그 이름으로 구동한다. 지금은 `move`와 `demo`(`kDemoServoId`)가 숫자 ID를 그대로 쓴다
- 서보 버스의 sync read/write: 지금은 관절마다 따로 읽고 쓴다. 서보 응답 지연이 공장 기본값(500us)이면 계산상 관절 하나에 약 1.4ms가 들어, 관절 6개쯤부터 제어 주기(10ms)가 빠듯하다 (재 보지는 않았다). 넣으면 버스를 가진 `Arm`이 관절들의 읽기·쓰기를 한 번에 하게 된다
