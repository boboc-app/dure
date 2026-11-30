# network

로봇 노드 펌웨어의 네트워크 코드. WiFi에 접속하고 [노드 UDP 프로토콜](../../../../protocol/node-udp/) 패킷을 받아 해석한다. 로봇 종류와 무관한 PlatformIO 라이브러리다.

## 쓰는 법

로봇 펌웨어 프로젝트의 `platformio.ini`에 넣는다. 경로는 `robots/{종류}/firmware/` 기준이다.

```ini
lib_extra_dirs = ../../common/firmware
lib_deps = nanopb/Nanopb@0.4.93
custom_nanopb_protos =
    +<../../../protocol/node-udp/node.proto>
```

`node.pb.h`는 이 라이브러리가 아니라 프로젝트 쪽에서 nanopb로 생성한다. 그래서 `custom_nanopb_protos`가 없으면 빌드가 실패한다.

```cpp
WifiLink wifi;
NodeUdp udp(wifi);  // UDP는 WiFi 위에서 동작한다

void setup() {
  wifi.begin(ssid, password);
  udp.begin(port, robotId);
}

void loop() {
  wifi.update();
  RxPacket packet;
  while (udp.receive(packet)) { /* 처리 */ }
}
```

## 구성

| 파일 | 하는 일 |
|---|---|
| `wifi_link` | `WifiLink`: STA 접속, 모뎀 절전 끄기, 끊김 기록과 재접속 (끊긴 채 10초가 지나면 직접 재시도) |
| `node_udp` | `NodeUdp`: `WifiLink` 위에서 UDP 소켓을 열고, 받은 데이터그램 중 유효한 패킷만 넘긴다 |
| `node_packet` | 데이터그램 해석. 아두이노에 의존하지 않는다 |

## 수신 처리 순서

1. 길이 확인 (4 ~ 223바이트)
2. CRC-32 확인
3. Protobuf 디코딩 (반복 필드가 8개를 넘으면 실패)
4. `version` = 1, `robot_id` = 이 노드
5. 제어 서버 → 노드 방향의 메시지인지 (State, Ack, body 없음은 버림)

하나라도 어긋나면 버리고 사유별로 센다 (`NodeUdp::count`).

## 아직 하지 않은 것

- seq 처리: 오래된 Stream 패킷 버리기. 송신 측 재시작 시 처리를 정한 뒤 넣는다
- State·Ack 송신 (회신 주소 결정 방식 미정)
