# protocol

계층 간 메시지 정의의 **단일 출처**. 각 소비자는 여기 있는 `.proto`에서 코드를 생성하며, 생성된 코드는 저장소에 커밋하지 않는다.

| 디렉토리 | 구간 | 상태 |
|---|---|---|
| [`node-udp/`](node-udp/) | 제어 서버 ↔ 로봇 노드 (UDP) | 초안 |
| [`fleet-mqtt/`](fleet-mqtt/) | 관제 서버 ↔ 제어 서버 (MQTT) | 미설계 |

## 규칙

- 모든 계층 간 메시지에 버전을 둔다 (Protobuf 패키지 `dure.<구간>.v<N>` + 봉투의 `version` 필드)
- 필드 번호는 재사용하지 않는다. 지운 필드는 `reserved`로 막는다
- 호환되지 않는 변경은 패키지 버전을 올린다 (`v1` → `v2`)

## 코드 생성 위치

| 소비자 | 방법 |
|---|---|
| 펌웨어 (nanopb) | PlatformIO 빌드 시 자동 생성 (`custom_nanopb_protos`) |
| tools (Python) | `make -C tools proto` → `tools/dure_tools/_gen/` |
| 제어 서버 (C++) | CMake에서 `protobuf_generate` |
