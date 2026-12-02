# network

로봇 노드 펌웨어의 네트워크 코드. WiFi에 접속하고, 제어 채널로 [노드 UDP 프로토콜](../../../../protocol/node-udp/) 패킷을 받아 해석한다. 로봇 종류와 무관한 PlatformIO 라이브러리다. 설정은 [`config`](../config/) 라이브러리로 읽는다.

## 쓰는 법

로봇 펌웨어 프로젝트의 `platformio.ini`에 넣는다. 경로는 `robots/{종류}/firmware/` 기준이다.

```ini
board_build.filesystem = littlefs
lib_extra_dirs = ../../common/firmware
lib_deps = nanopb/Nanopb@0.4.93
custom_nanopb_protos =
    +<../../../protocol/node-udp/node.proto>
```

`node.pb.h`는 이 라이브러리가 아니라 프로젝트 쪽에서 nanopb로 생성한다. 그래서 `custom_nanopb_protos`가 없으면 빌드가 실패한다.

`main`은 `ControlChannel`만 안다. WiFi 연결(`WifiLink`)과 UDP 소켓(`UdpSocket`)은 `ControlChannel`이 갖고 시작시키며, 이후 WiFi 연결 유지는 WiFi 이벤트와 타이머가 맡는다.

```cpp
#include "service/control_channel.h"

DeviceConfig config("/config.ini");
ControlChannel control(config);  // WiFi 연결은 ControlChannel 안에 있다

void setup() {
  control.begin();  // 설정 읽기 → WiFi 시작(처음 한 번) → 소켓 열기. 연결은 기다리지 않는다
}

void loop() {
  RxPacket packet;
  while (control.receive(packet)) { /* 처리 */ }
}
```

## 설정 (`config.ini`)

| 키 | 쓰는 곳 | 값 |
|---|---|---|
| `wifi.ssid` | `WifiLink` | 1~32바이트 |
| `wifi.password` | `WifiLink` | 64바이트 이하. 없으면 비밀번호 없는 AP |
| `node.robot_id` | `ControlChannel` | 1 이상. 0은 proto3에서 "값 없음"과 구분되지 않아 쓰지 않는다 |
| `control.port` | `ControlChannel` | 1~65535 |

## 구성

[설계 원칙](../../../../README.md#설계-원칙)의 계층대로 `src/` 아래를 나눈다. 의존은 아래로만 향한다.

| 파일 | 계층 | 하는 일 |
|---|---|---|
| `src/service/control_channel` | service | `ControlChannel`: WiFi 연결과 UDP 소켓을 갖고, 받은 데이터그램을 `node_packet`으로 검사해 유효한 패킷만 넘긴다 |
| `src/driver/node_packet` | driver | 데이터그램 해석. 아두이노에 의존하지 않는다 |
| `src/io/wifi_link` | io | `WifiLink`: STA 접속, 모뎀 절전 끄기, 연결 상태 추적. 끊긴 채 10초 동안 진전이 없으면 직접 재접속 |
| `src/io/udp_socket` | io | `UdpSocket`: 포트에 묶어 데이터그램을 받는다. 패킷마다 힙을 쓰지 않도록 lwIP 소켓을 직접 쓰고, 부르는 쪽 버퍼에 담는다 |

## 수신 처리 순서

1. 길이 확인 (4 ~ 223바이트)
2. CRC-32 확인
3. Protobuf 디코딩 (반복 필드가 8개를 넘으면 실패)
4. `version` = 1, `robot_id` = 이 노드
5. 제어 서버 → 노드 방향의 메시지인지 (State, Ack, body 없음은 버림)

하나라도 어긋나면 버리고 사유별로 센다 (`ControlChannel::count`).

## 아직 하지 않은 것

- seq 처리: 오래된 Stream 패킷 버리기. 송신 측 재시작 시 처리를 정한 뒤 넣는다
- State·Ack 송신 (회신 주소 결정 방식 미정)
