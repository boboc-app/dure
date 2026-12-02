# Dure — 작업 메모

다중 로봇 관제·제어 프레임워크 (개인 토이 프로젝트). 구조와 원칙은 `README.md`.

## 규칙

- 문서·주석은 한국어로 쓴다. 식별자는 영어.
- `protocol/`이 메시지 정의의 단일 출처다. 생성 코드는 커밋하지 않는다. 필드 번호는 재사용하지 않는다.
- 서버(`servers/`)에 로봇 종류별 코드를 넣지 않는다. 로봇 종류별 코드는 `robots/{종류}/`.
- 이른 추상화를 피한다. 지금 필요한 것만 만든다.
- 계층을 지킨다. 펌웨어는 장치 종류(`servo`, `network`) 아래를 `io` → `driver` → `service`로 나누고, 의존은 아래로만 향한다. `main`은 `service`만 안다. 나눠 쓰는 것은 그것을 쓰는 객체들을 가진 쪽이 만들어 넘긴다 (`README.md` 설계 원칙).

## 하드웨어

ESP32-S3 N16R8 (GPIO35~37은 옥탈 PSRAM이 사용), Waveshare ST3215 × 6 (SO-101. Feetech STS 계열과 메모리 표가 같다),
Waveshare Bus Servo Adapter (A) (UART 헤더에 같은 이름끼리 연결, 점퍼 A).
