# Dure (가칭)

저가형 로봇팔을 직접 만들고, 여러 대의 로봇을 하나의 관제 시스템에서 제어하는 프레임워크.
이후 다른 종류의 로봇(이동 로봇 등)과 ML 정책·LLM을 인터페이스로 붙일 수 있는 구조를 지향한다.
개인 토이 프로젝트이며, C++·ROS 2·Python과 Kotlin/Spring을 함께 쓴다.

## 단계

1. 로봇팔 1대 제작 (SO-101 기반, 시리얼 버스 서보)
2. 로봇팔 2대 이상 + 관제·제어 서버
3. 안정성 고도화

이후: 원격조작·데이터 수집, ML 정책 연동, 프레임워크 배포(템플릿)

## 아키텍처 (3계층)

```
브라우저 ──HTTP/WS──▶ 관제 서버 ──MQTT──▶ 제어 서버 ──UDP──▶ 로봇 노드 ×N
                     (Spring Kotlin)      (ROS 2 C++)        (ESP32-S3)
```

| 계층 | 스택 | 하는 일 |
|---|---|---|
| 관제 서버 | Spring Kotlin WebFlux | 웹 대시보드, 사용자 요청(HTTP), 작업 지시, 상태·이력 저장 |
| 제어 서버 | ROS 2, C++ (ML 정책은 Python) | 여러 로봇의 실제 동작 조율, 궤적, 원격조작, 데이터 기록 |
| 로봇 노드 | ESP32-S3 N16R8, C++ (PlatformIO + Arduino) | 로봇 1대의 관절 명령 실행, 상태 수집, 안전 정지 |

서보 어댑터 보드(Waveshare Bus Servo Adapter (A))는 코드가 없는 전원·신호 변환 장치다.

### 통신

| 구간 | 방식 | 정의 |
|---|---|---|
| 브라우저 ↔ 관제 | HTTP / WebSocket (JSON) | 관제 서버 |
| 관제 ↔ 제어 | MQTT (Mosquitto 1대, 토픽 접두어 + ACL로 구역 분리), Protobuf | [`protocol/fleet-mqtt`](protocol/fleet-mqtt/) (미설계) |
| 제어 ↔ 로봇 | UDP 바이너리 패킷 (Protobuf) | [`protocol/node-udp`](protocol/node-udp/) (초안) |

## 설계 원칙

- 안전은 노드가 집행한다: 명령·하트비트가 끊기면 ESP32가 스스로 정지. 비상정지는 어디서 걸든 최종 실행은 노드.
- 빠른 경로와 느린 경로를 분리한다: 실시간 관절 명령은 UDP, 관제 메시지는 MQTT.
- 모든 계층 간 메시지에 버전을 둔다. Protobuf 필드 번호는 재사용하지 않는다.
- 로봇 종류별 코드는 `robots/{종류}` 안에 모은다. 서버는 로봇 종류를 몰라도 동작해야 한다.
- 코드도 계층을 지킨다: 위 계층은 바로 아래 계층의 객체에만 일을 시키고, 그 아래의 세부(통신, 연결, 소켓 등)는 그 객체가 맡는다.
  - 예: 노드 펌웨어의 `main`은 `Joint`만 알고 서보는 모른다. 서보와의 통신은 `Joint`가 전담한다. 요청은 `ControlChannel`로만 받고, WiFi 연결과 UDP 소켓은 `ControlChannel`이 관리한다.
  - 아래 계층 객체는 그것을 쓰는 객체가 갖고(멤버) 시작시킨다. 여러 객체가 나눠 쓰는 것(설정 파일, 서보 여러 개가 물린 버스 등)은 그 객체들을 가진 쪽이 만들어 넘긴다.
  - 계층과 인터페이스는 별개다. 계층은 책임과 소유를 나누는 것이고, 인터페이스는 바꿔 끼울 필요가 있을 때만 만든다 (예: 서보 종류를 바꿀 수 있게 둔 `PositionServo`).
- 이른 추상화를 피한다: 로봇팔 한 종류로 끝까지 만든 뒤, 두 번째 종류를 붙일 때 공통점을 뽑는다.
- 실물 로봇이 1대일 때도 가상 로봇(같은 UDP 프로토콜을 쓰는 에뮬레이터)으로 다중 로봇을 테스트한다.

## 저장소 구조

`protocol/`, `robots/common/firmware/`, `robots/arm/firmware/`, `tools/` 외에는 아직 빈 디렉토리다 (`.gitkeep`). 해당 작업을 시작할 때 채운다.

```
protocol/                 계층 간 메시지 정의의 단일 출처
  node-udp/               제어 서버 ↔ 로봇 노드
  fleet-mqtt/             관제 서버 ↔ 제어 서버
servers/                  로봇 종류와 무관한 코드만
  dashboard-server/       관제 서버
  control-server/         제어 서버
robots/                   로봇 종류별 펌웨어·ROS 패키지·설정
  common/                 펌웨어 공통, 서보 드라이버
    firmware/config/      설정 파일 (보드의 LittleFS에 올린 INI)
    firmware/network/     WiFi 접속, 제어 채널 (노드 UDP)
    firmware/servo/       서보 인터페이스, Feetech STS 계열 드라이버
  arm/                    로봇팔 (이후 car 등)
    firmware/             노드 펌웨어 (PlatformIO)
tools/                    Python 스크립트 (테스트, 캘리브레이션, 가상 로봇, 디버그 구독기)
  send_node_packet.py     노드 UDP 테스트 패킷 송신
hardware/                 부품, 배선
deploy/                   배포 설정
docs/                     문서
```

## 라이선스

[Apache-2.0](LICENSE)
