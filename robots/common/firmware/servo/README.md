# servo

Feetech STS 시리즈 서보(STS3215 등) 드라이버. 반이중 UART 하나에 ID로 물린 서보의 레지스터를 읽고 쓴다. 로봇 종류와 무관한 PlatformIO 라이브러리다.

## 쓰는 법

로봇 펌웨어 프로젝트의 `platformio.ini`에 `lib_extra_dirs = ../../common/firmware`가 있으면 된다.

```cpp
StsBus bus(Serial1);

void setup() {
  bus.begin(1000000, rxPin, txPin);  // STS3215 공장 기본 속도
}

void loop() {
  uint8_t data[2];
  const ServoReply reply = bus.read(1, sts::reg::kPresentPosition, data, sizeof(data));
  if (reply.result == BusResult::kOk) {
    const int16_t position = sts::decodeSignMagnitude(sts::readU16(data), 15);  // [스텝]
  }
}
```

`read`·`write`는 서보의 응답을 받거나 시간이 다 될 때까지 막는다 (최대 약 1ms). 결과별 누적 수는 `StsBus::count`로 본다.

## 배선

서보 어댑터 보드가 UART의 TX·RX를 서보 신호선 하나로 합친다고 본다. 어댑터가 보낸 바이트를 RX로 되돌려 주는지(에코)는 상관없다. 에코가 오면 건너뛴다.

## 구성

| 파일 | 하는 일 |
|---|---|
| `sts_packet` | 명령 패킷 만들기, 응답 프레임 해석, 부호 있는 값 풀기. 아두이노에 의존하지 않는다 |
| `sts_bus` | `StsBus`: 명령을 보내고 응답을 기다린다 |
| `sts_registers` | 메모리 표 중 쓰는 주소와 응답의 상태 비트 |

## 응답 처리 순서

1. 보내기 전에 RX에 남은 바이트(이전 명령에 늦게 온 응답 등)를 버린다
2. 다 보낼 때까지 기다린 뒤 응답을 기다린다: 1ms + 응답 길이만큼의 전송 시간
3. 헤더(`0xFF 0xFF`)를 찾고, LEN 범위와 체크섬을 확인한다
4. 보낸 명령과 바이트가 같은 프레임은 에코로 보고 건너뛴다. 2바이트 읽기 명령의 에코는 응답과 모양·체크섬까지 같아서, 걸러내지 않으면 엉뚱한 값을 읽은 것으로 받아들인다
5. ID와 데이터 길이가 맞으면 `kOk`. 아니면 깨진 프레임을 봤을 때 `kCorrupt`, 아무것도 없었으면 `kTimeout`

## 서보 쪽 설정에 대한 가정

이 라이브러리는 서보의 EEPROM을 쓰지 않는다.

- 통신 속도 1Mbps (공장 기본값)
- 응답 지연(`Return_Delay_Time`, 주소 7): 공장 기본값 250(500us)까지 기다린다. LeRobot 설정 도구를 거친 서보는 0(2us)이라 더 빠르다
- 응답 레벨(`Response_Status_Level`, 주소 8): 공장 기본값 1. 쓰기에도 응답한다고 본다

## 아직 하지 않은 것

- 여러 서보를 한 패킷으로 읽고 쓰기(sync read/write): 팔 전체를 구동할 때 넣는다
- EEPROM 쓰기 (ID, 응답 지연, 영점 오프셋 등)
