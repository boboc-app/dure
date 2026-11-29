# dashboard-server

Dure 관제 서버. Spring Boot + Kotlin + WebFlux.

## 역할

- 웹 대시보드 제공
- 사용자 요청 수신 (HTTP / WebSocket, JSON)
- ROS 2 제어 서버에 MQTT(Mosquitto)로 작업 지시 (페이로드: `protocol/fleet-mqtt` Protobuf)
- 로봇 상태·작업 이력 저장

## 실행 방법

JDK 21 필요.

```bash
./gradlew bootRun   # http://localhost:8080
./gradlew test
```

- `GET /api/v1/robots` — 로봇 목록 (현재는 항상 `[]`)
- `GET /actuator/health`, `GET /actuator/info`

## 현재 상태

- 스켈레톤만 있음: 앱 진입점, 빈 로봇 목록 엔드포인트 하나, actuator(health/info)
- MQTT, DB, Protobuf 없음

## 이후 붙일 것

- MQTT 클라이언트 (Mosquitto 연결, 작업 지시 발행 / 상태 구독)
- `protocol/fleet-mqtt` Protobuf 코드 생성 (Gradle 빌드에 연동)
- WebSocket으로 대시보드에 로봇 상태 푸시
- 상태·작업 이력 저장
