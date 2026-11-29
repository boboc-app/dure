# 아키텍처

## 3계층

```mermaid
flowchart LR
  B[브라우저] -- "HTTP / WebSocket (JSON)" --> D[관제 서버<br/>Spring Kotlin WebFlux]
  D -- "MQTT + Protobuf<br/>(Mosquitto)" --> C[제어 서버<br/>ROS 2 C++]
  C -- "UDP + Protobuf<br/>(node-udp)" --> N1[로봇 노드 1<br/>ESP32-S3]
  C -- UDP --> N2[로봇 노드 2]
  C -- UDP --> V[가상 로봇<br/>tools]
  N1 -- "시리얼 버스" --> S1[서보 어댑터 → STS3215 ×6]
```

| 계층 | 위치 | 하는 일 |
|---|---|---|
| 관제 서버 | `servers/dashboard-server` | 웹 대시보드, 사용자 요청(HTTP), 작업 지시, 상태·이력 저장 |
| 제어 서버 | `servers/control-server` | 여러 로봇의 실제 동작 조율, 궤적, 원격조작, 데이터 기록, 이후 ML 정책 실행(Python) |
| 로봇 노드 | `robots/{종류}/firmware` | 로봇 1대의 관절 명령 실행, 상태 수집, 안전 정지 |

서보 어댑터 보드는 코드가 없는 전원·신호 변환 장치다.

## 통신

| 구간 | 방식 | 정의 |
|---|---|---|
| 브라우저 ↔ 관제 | HTTP / WebSocket (JSON) | 관제 서버 코드 |
| 관제 ↔ 제어 | MQTT (Mosquitto 1대, 토픽 접두어 + ACL로 구역 분리), Protobuf | `protocol/fleet-mqtt/` (미설계) |
| 제어 ↔ 로봇 | UDP 바이너리 패킷 (Protobuf + CRC-32) | `protocol/node-udp/` |

## 설계 원칙

- **안전은 노드가 집행한다.** 명령·하트비트가 끊기면 ESP32가 스스로 정지한다. 비상정지는 어디서 걸든 최종 실행은 노드.
- **빠른 경로와 느린 경로를 분리한다.** 실시간 관절 명령은 UDP, 관제 메시지는 MQTT.
- **모든 계층 간 메시지에 버전을 둔다.** Protobuf 필드 번호는 재사용하지 않는다.
- **로봇 종류별 코드는 `robots/{종류}` 안에 모은다.** 서버는 로봇 종류를 몰라도 동작해야 한다.
- **이른 추상화를 피한다.** 로봇팔 한 종류로 끝까지 만든 뒤, 두 번째 종류를 붙일 때 공통점을 뽑는다.
- **가상 로봇으로 다중 로봇을 테스트한다.** 실물이 1대일 때도 같은 UDP 프로토콜을 쓰는 에뮬레이터로 여러 대를 띄운다.

## 같은 규칙을 여러 곳에서 구현하는 부분

노드 프로토콜은 세 언어로 구현된다. 한 곳을 고치면 나머지도 고치고, 각자의 테스트로 확인한다.

| 내용 | Python (tools) | C++ 펌웨어 | C++ 제어 서버 |
|---|---|---|---|
| 패킷 코덱·부류 표 | `node_udp/codec.py` | `common/firmware/src/dure/node_protocol.*` | `dure_node_link/src/codec.cpp` |
| 노드 동작 규칙 | `virtual_robot/node.py` | `arm/firmware/src/node_core.*` | — |
| 로봇팔 관절 표 | `robots/arm/config/arm.yaml` | `arm/firmware/include/arm_config.h` | (yaml을 읽을 예정) |

세 코덱 모두 같은 하트비트 패킷(`080110011801620021f8a2ed`)을 만드는지 테스트한다. 정식 테스트 벡터는 `protocol/node-udp/test-vectors/`에 둘 예정이다.

## 저장소 구조

```
protocol/   계층 간 메시지 정의의 단일 출처 (node-udp, fleet-mqtt)
servers/    dashboard-server, control-server (로봇 종류와 무관한 코드만)
robots/     common(펌웨어 공통, 서보 드라이버), arm, (이후 car 등)
tools/      Python: 코덱, 가상 로봇, 디버그 CLI, (이후) 캘리브레이션·디버그 구독기
hardware/   부품, 배선
deploy/     Mosquitto 등 배포 설정
docs/       문서
```
