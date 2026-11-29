# 관제 ↔ 제어 MQTT 프로토콜 (미설계)

관제 서버(`servers/dashboard-server`)와 제어 서버(`servers/control-server`) 사이의 메시지 정의가 들어갈 자리. 아직 설계 전이다.

## 이미 정한 것

- 브로커: Mosquitto 1대 (`deploy/mosquitto/`)
- 구역 분리: 토픽 접두어 + ACL
- 페이로드: Protobuf. 패키지에 버전을 둔다 (예: `dure.fleet.v1`). 필드 번호는 재사용하지 않는다
- 로봇 종류를 몰라도 동작해야 한다 (관절 수 등은 데이터로 전달)

## 정할 것

- 토픽 트리와 접두어 (예: `dure/v1/fleet/...`, `dure/v1/robot/{id}/...`)
- 클라이언트별 ACL (dashboard / control / debug 구독기)
- 메시지 목록: 로봇 목록·상태 요약, 작업 지시와 결과, 비상정지, 로그·이벤트
- QoS·retain 정책 (상태 요약은 retain, 명령은 QoS 1 등)
- 작업 지시의 멱등성 (작업 ID)
