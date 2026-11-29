# Dure — 작업 메모

다중 로봇 관제·제어 프레임워크 (개인 토이 프로젝트). 구조와 원칙은 `docs/architecture.md`, 진행 상황은 `docs/roadmap.md`.

## 규칙

- 문서·주석은 한국어로 쓴다. 식별자는 영어.
- `protocol/`이 메시지 정의의 단일 출처다. 생성 코드는 커밋하지 않는다. 필드 번호는 재사용하지 않는다.
- 서버(`servers/`)에 로봇 종류별 코드를 넣지 않는다. 로봇 종류별 코드는 `robots/{종류}/`.
- 이른 추상화를 피한다. 로봇팔에서만 쓰는 것을 `robots/common/`으로 미리 옮기지 않는다.
- 노드 UDP 규칙 중 설계 세션에서 정하지 않은 것은 `protocol/node-udp/README.md`의 "스켈레톤에서 임시로 정한 것" 표에 적는다.

## 함께 고쳐야 하는 파일

- 노드 동작 규칙: `tools/dure_tools/virtual_robot/node.py` ↔ `robots/arm/firmware/src/node_core.cpp` (+ 각 테스트)
- 패킷 코덱·부류 표: `tools/dure_tools/node_udp/codec.py` ↔ `robots/common/firmware/src/dure/node_protocol.cpp` ↔ `servers/control-server/dure_node_link/src/codec.cpp`
- 로봇팔 관절 표: `robots/arm/config/arm.yaml` ↔ `robots/arm/firmware/include/arm_config.h`

## 테스트

- tools: `make -C tools test` (먼저 `make -C tools install`)
- 펌웨어: `cd robots/arm/firmware && pio test -e native`, `pio run -e esp32s3` (빌드에는 `include/secrets.h`가 필요: `secrets.example.h` 복사)
- 제어 서버: 저장소 루트에서 `colcon build --base-paths servers/control-server` 후 `colcon test`
- 관제 서버: `cd servers/dashboard-server && ./gradlew build`

## 하드웨어

ESP32-S3 N16R8 (GPIO35~37은 옥탈 PSRAM이 사용), Feetech STS3215 × 6, 서보 버스 UART1 (TX 17 / RX 18), 1 Mbps.
