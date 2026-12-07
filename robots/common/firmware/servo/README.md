# servo

로봇 노드 펌웨어의 서보 코드. 서보를 쓰는 쪽(관절 등)이 의존하는 인터페이스 `PositionServo`와, 그 구현인 Feetech STS 계열 드라이버가 있다. 로봇 종류와 무관한 PlatformIO 라이브러리다. 설정은 [`config`](../config/) 라이브러리로 읽는다.

## 구조

[설계 원칙](../../../../README.md#설계-원칙)의 계층대로 `src/` 아래를 나눈다. 의존은 아래로만 향한다.

```
service   팔·관절, 서보 ID 설정 (robots/arm/firmware/src/service/arm·joint·servo_setup. 로봇팔의 배선을 쓰므로 이 라이브러리 밖에 있다)
  │  PositionServo: 위치 [스텝], 한 바퀴 스텝 수, 상태 읽기, 토크, 목표 쓰기
  ▼
driver    StsServo (Feetech STS 계열: STS3215, Waveshare ST3215 등), 메모리 표 (sts_registers.h),
          ID 찾기·바꾸기 (sts_ids.h)
  │
  ▼
io        StsBus (반이중 UART), 패킷 (sts_packet.h), 결과 코드 ServoResult (servo_result.h)
```

관절의 제어 코드는 `PositionServo`만 쓰고, 메모리 표·패킷 형식·통신 방식은 구현 안에 둔다. 위치는 서보 고유 단위(스텝)로 주고받고, 각도로 바꾸는 일은 관절이 `stepsPerTurn()`으로 한다. 그래서 해상도가 다른 서보로 바꿔도 제어 코드는 그대로다.

로봇팔 펌웨어에서는 팔(`Arm`)이 버스를 갖는다. 관절(`Joint`)은 서보를 하나씩 갖고 그 서보와의 통신을 전담한다. `main`은 `Arm`만 안다.

## 쓰는 법

로봇 펌웨어 프로젝트의 `platformio.ini`에 `lib_extra_dirs = ../../common/firmware`가 있으면 된다.

```cpp
#include "driver/sts_servo.h"  // io/sts_bus.h, driver/position_servo.h도 함께 들어온다

StsBus bus(Serial1);                       // 서보 여러 개가 버스 하나를 나눠 쓴다
StsServo stsServo(bus, config, "joint1");  // 설정 [joint1]의 servo_id
PositionServo& servo = stsServo;           // 제어 코드는 이것만 쓴다

bus.begin(1000000, rxPin, txPin);  // Feetech STS 계열 공장 기본 속도
if (stsServo.begin()) {            // 설정을 읽고 서보를 확인해 출력한다
  ServoState state;
  if (servo.readState(state) == ServoResult::kOk) { /* state.position [스텝] ... */ }
}
```

로봇팔 펌웨어에서는 버스가 `Arm`에, 서보가 `Joint`에 있다 ([`service/arm.h`](../../../arm/firmware/src/service/arm.h), [`service/joint.h`](../../../arm/firmware/src/service/joint.h)).

`PositionServo`의 함수는 서보의 응답을 받거나 시간이 다 될 때까지 막는다 (STS는 최대 약 1ms). 결과는 `ServoResult`(`ok`, `timeout`, `corrupt`, `bad_request`)이고, STS의 결과별 누적 수는 `StsBus::count`로 본다.

## 설정 (`config.ini`)

| 키 | 쓰는 곳 | 값 |
|---|---|---|
| `<섹션>.servo_id` | `StsServo` | 서보 ID (0~253). 서보마다 섹션이 하나씩 있고, 섹션 이름은 서보를 쓰는 쪽이 생성자에 준다 (로봇팔은 관절마다 `joint<n>`). 없거나 틀리면 `begin()`이 false이고, 이후 명령은 `bad_request` |

## Feetech STS 계열 (`StsServo`)

[Waveshare ST 계열 메모리 표](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation)와 STS3215(Feetech SDK, LeRobot)의 메모리 표가 쓰는 주소·바이트 순서·부호 비트까지 같아서, 같은 드라이버로 다룬다.

- 한 바퀴 4096스텝, 위치 모드에서 0~4095
- 부팅 때 모델 번호(주소 3~4)와 토크 상태를 읽어 출력한다. 모델 번호로 동작을 바꾸지는 않는다 (STS3215는 777. ST3215 값은 공식 자료에 없어 보드에서 확인한다)
- 상태: 위치, 부하(0.1% 단위, 부호 비트 10), 전압(0.1V), 온도, 응답의 상태 비트(bit0 전압, bit1 각도 센서, bit2 과열, bit3 과전류, bit5 과부하)

| 파일 | 하는 일 |
|---|---|
| `src/driver/position_servo.h` | `PositionServo` 인터페이스, `ServoState` |
| `src/driver/sts_servo` | `StsServo`: `PositionServo` 구현 |
| `src/driver/sts_registers.h` | 메모리 표 중 쓰는 주소 |
| `src/driver/sts_ids` | 버스에 물린 서보의 ID 찾기(`sts::scanIds`)·바꾸기(`sts::changeId`) |
| `src/io/sts_bus` | `StsBus`: 명령을 보내고 응답을 기다린다 |
| `src/io/sts_packet` | 명령 패킷 만들기, 응답 프레임 해석, 부호 있는 값 풀기. 아두이노에 의존하지 않는다 |
| `src/io/servo_result.h` | 명령 결과 코드 `ServoResult`. 버스가 만들고 드라이버를 거쳐 위로 그대로 올라간다 |

### 배선

서보 어댑터 보드가 UART의 TX·RX를 서보 신호선 하나로 합친다고 본다. 지금 쓰는 어댑터는 [Waveshare Bus Servo Adapter (A)](https://www.waveshare.com/wiki/Bus_Servo_Adapter_(A))이고, [회로도](https://files.waveshare.com/wiki/Bus-Servo-Adapter-(A)/Bus%20Servo%20Adapter%20(A)-Sch.pdf)로 확인한 동작은 아래와 같다 (배선은 [로봇팔 펌웨어 README](../../../arm/firmware/#배선)).

- 호스트 TX가 0인 동안만 버퍼(74LVC1G126)가 신호선을 0으로 끌어내린다. 1은 풀업(10kΩ, 3.3V)이 만든다
- 그동안 수신 버퍼(74LVC1G125)가 꺼져 호스트 RX는 1에 머문다. 그래서 **에코가 없다**
- 논리 회로는 모두 3.3V다

에코를 돌려주는 어댑터를 써도 되도록 드라이버는 에코를 건너뛴다. Bus Servo Adapter (A)에서는 이 처리가 쓰이지 않을 뿐 해는 없다.

### 응답 처리 순서

1. 보내기 전에 RX에 남은 바이트(이전 명령에 늦게 온 응답 등)를 버린다
2. 다 보낼 때까지 기다린 뒤 응답을 기다린다: 1ms + 응답 길이만큼의 전송 시간
3. 헤더(`0xFF 0xFF`)를 찾고, LEN 범위와 체크섬을 확인한다
4. 보낸 명령과 바이트가 같은 프레임은 에코로 보고 건너뛴다. 2바이트 읽기 명령의 에코는 응답과 모양·체크섬까지 같아서, 걸러내지 않으면 엉뚱한 값을 읽은 것으로 받아들인다
5. ID와 데이터 길이가 맞으면 `ok`. 아니면 깨진 프레임을 봤을 때 `corrupt`, 아무것도 없었으면 `timeout`

### ID 찾기·바꾸기 (`sts_ids`)

서보는 버스에서 ID로만 구별되고, 출하 때는 모두 ID 1이다. 그래서 조립 전에 서보마다 ID를 정해 둔다. 로봇팔에서는 서보 ID 설정 펌웨어(env `servo-setup`)의 `scan`·`setid` 명령으로 한다 ([사용법](../../../arm/firmware/#서보-id-정하기)). 로봇을 움직이는 노드 펌웨어에는 넣지 않는다.

- `scanIds`: ID 0~253에 모델 번호 읽기를 보내, 응답한 ID의 모델 번호와 현재 위치를 출력한다. 응답 없는 ID마다 약 1ms를 기다리므로 모두 약 0.3초 걸린다. 버스와 같은 속도(1Mbps)로 설정된 서보만 찾는다
- 서보가 있는지 볼 때(스캔, `changeId`의 `from`) 위치까지 읽는다. ID가 같은 서보가 둘이면 모델 번호 응답은 똑같아서 겹쳐도 멀쩡해 보일 수 있지만, 위치는 서보마다 달라 겹치면 깨지기 쉽다
- `changeId(from, to)`: 아래 순서로 바꾼다. 바뀌지 않았으면 옛 ID로 다시 잠근다
  1. `from`이 응답하는지(깨진 응답이면 같은 ID 서보가 둘 이상일 수 있어 바꾸지 않는다), `to`에 응답하는 서보가 없는지 확인한다
  2. 잠금(주소 55)에 0을 써서, EEPROM에 쓴 값이 전원을 꺼도 남게 한다
  3. ID(주소 5)에 `to`를 쓴다. 이 쓰기의 응답이 옛 ID로 오는지 새 ID로 오는지는 자료에 없어서 응답은 보지 않는다
  4. 10ms 간격으로 5번까지 `to`로 읽어 바뀐 것을 확인한다. EEPROM에 저장하는 동안 응답하지 않을 수 있어서다 (간격과 횟수는 임시값)
  5. 새 ID로 잠금에 1을 쓴다. 잠금은 RAM이라 전원을 켜면 1이므로, 이 쓰기가 실패해도 전원을 다시 넣으면 잠긴다
- 바꾼 ID가 EEPROM에 남았는지는 서보 전원을 다시 넣은 뒤 스캔해서 확인한다
- ID가 같은 서보가 둘 이상 물려 있으면 응답이 겹친다. 깨진 응답(`corrupt`)이 오면 그렇다고 출력하고 바꾸지 않지만, 위치까지 같아 겹친 응답이 멀쩡해 보이면 구별하지 못하고 모두 같은 새 ID로 바뀐다. 바꿀 ID를 가진 서보는 버스에 하나만 둔다
- 스캔과 ID 변경에 쓴 명령도 `StsBus::count`에 들어간다 (응답 없는 ID마다 `timeout` 1)

### 서보 쪽 설정에 대한 가정

이 드라이버는 ID를 바꿀 때(`sts::changeId`) 말고는 서보의 EEPROM을 쓰지 않는다.

- 통신 속도 1Mbps (공장 기본값)
- 응답 지연(`Return_Delay_Time`, 주소 7): 공장 기본값 250(500us)까지 기다린다. LeRobot 설정 도구를 거친 서보는 0(2us)이라 더 빠르다
- 응답 레벨(주소 8): 공장 기본값 1. 쓰기에도 응답한다고 본다

## 다른 서보 붙이기

- **STS 계열과 메모리 표가 같은 모델**: 코드는 그대로 두고 보드에서 확인한다. 부팅 출력의 모델 번호, 1초마다 찍히는 `raw`·`volt`·`temp`가 그럴듯한지, 손으로 돌릴 때 `raw`가 0~4095 안에서 움직이는지 본다
- **해상도·위치 범위만 다른 Feetech 모델**: `StsServo`의 `stepsPerTurn`·`minPosition`·`maxPosition`을 모델에 따라 바꾼다 (지금은 4096스텝 고정)
- **메모리 표나 프로토콜이 다른 서보** (Feetech SCS 계열, Dynamixel 등): `PositionServo`를 구현하는 클래스를 `src/driver/`에, 버스가 다르면 그 버스를 `src/io/`에 새로 만든다. 그리고 로봇팔 펌웨어에서 `Joint`의 서보 멤버(`StsServo`)와 `Arm`의 버스 멤버(`StsBus`)를 그것으로 바꾼다. 고칠 곳은 그 멤버를 직접 쓰는 곳(`Joint`의 생성자·`begin`·`printStatus`·`servoId`, `Arm`의 생성자·`begin`·`printStatus`와 관절 수 상한)뿐이고, 제어 코드는 바꾸지 않는다. 서보 ID 설정 펌웨어의 `ServoSetup`도 그 버스와 그 서보에 맞는 ID 찾기·바꾸기로 바꾼다. 구현할 것은 아래 여섯 가지다
  - `stepsPerTurn`, `minPosition`, `maxPosition`: 위치 단위와 범위
  - `readState`: 위치 [스텝], 부하 비율, 전압 [V], 온도, 상태 비트
  - `setTorque`, `writeGoal`: 응답으로 적용을 확인한다. 범위 밖 목표는 보내지 않고 `bad_request`

설정 파일로 서보 종류를 고르는 기능은 두 번째 구현이 생길 때 넣는다.

## 아직 하지 않은 것

- 여러 서보를 한 패킷으로 읽고 쓰기(sync read/write): 지금은 서보마다 따로 읽고 쓴다. 관절이 늘어 제어 주기 안에 다 돌지 못하게 되면 넣는다
- ID 말고 다른 EEPROM 값 쓰기 (응답 지연, 영점 오프셋 등)
