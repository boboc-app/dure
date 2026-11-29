# Dure (가칭)

저가형 로봇팔을 직접 만들고, 여러 대의 로봇을 하나의 관제 시스템에서 제어하는 프레임워크.
이후 다른 종류의 로봇(이동 로봇 등)과 ML 정책·LLM을 인터페이스로 붙일 수 있는 구조를 지향한다.

```
브라우저 ──HTTP/WS──▶ 관제 서버 ──MQTT──▶ 제어 서버 ──UDP──▶ 로봇 노드 ×N
                     (Spring Kotlin)      (ROS 2 C++)        (ESP32-S3)
```

자세한 구조와 설계 원칙: [docs/architecture.md](docs/architecture.md) · 진행 상황: [docs/roadmap.md](docs/roadmap.md)

## 구성

| 경로 | 내용 | 스택 | 상태 |
|---|---|---|---|
| [`protocol/`](protocol/) | 계층 간 메시지 정의 (단일 출처) | Protobuf | node-udp 초안 |
| [`servers/dashboard-server/`](servers/dashboard-server/) | 관제 서버 | Spring Boot 4, Kotlin, WebFlux | 스켈레톤 |
| [`servers/control-server/`](servers/control-server/) | 제어 서버 | ROS 2 Jazzy, C++ | 노드 링크 |
| [`robots/arm/`](robots/arm/) | SO-101 기반 로봇팔 (펌웨어·설정) | ESP32-S3, PlatformIO, Arduino | 스켈레톤 |
| [`robots/common/`](robots/common/) | 펌웨어 공통 (패킷 코덱, 서보 드라이버) | C++ | 스켈레톤 |
| [`tools/`](tools/) | 가상 로봇, 디버그 CLI, 코덱 | Python | 동작 |
| [`deploy/`](deploy/) | Mosquitto | Docker Compose | 초안 |
| [`hardware/`](hardware/) | 부품, 배선 | | 초안 |

## 빠르게 돌려 보기 (실물 없이)

가상 로봇 3대를 띄우고 CLI로 움직인다.

```bash
cd tools
python -m venv .venv && source .venv/bin/activate
make install proto
```

```bash
dure-virtual-robot --count 3
```

다른 터미널에서

```bash
dure-node torque-on
dure-node move 0.5 -0.3 0.2 0 0 0.8 --duration-ms 1000
dure-node estop
dure-node --port 47101 --robot-id 2 state --seconds 2
```

ROS 2 제어 서버로 붙이려면 [servers/control-server](servers/control-server/README.md#실행) 참고.

## 테스트

| 대상 | 명령 |
|---|---|
| tools | `make -C tools test` |
| 펌웨어 (하드웨어 없이) | `cd robots/arm/firmware && pio test -e native` |
| 펌웨어 빌드 | `cd robots/arm/firmware && pio run -e esp32s3` (`include/secrets.h` 필요) |
| 제어 서버 | `colcon build --base-paths servers/control-server && colcon test --base-paths servers/control-server` |
| 관제 서버 | `cd servers/dashboard-server && ./gradlew build` |

## 라이선스

[MIT](LICENSE)
