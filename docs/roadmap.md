# 로드맵

## 0. 프로젝트 초안 (완료)

- [x] 저장소 구조, 문서
- [x] `protocol/node-udp` 초안 (`node.proto`, nanopb 옵션, 전송·동작 규칙)
- [x] tools: 코덱, 가상 로봇(N대), 디버그 CLI, 테스트
- [x] 로봇팔 펌웨어 스켈레톤: 안전 상태 기계·보간기(단위 테스트), STS 서보 드라이버, Wi-Fi/UDP (ESP32-S3 빌드 확인)
- [x] 제어 서버 스켈레톤: 노드 링크(하트비트, State 발행, 비상정지), 가상 로봇으로 확인
- [x] 관제 서버 스켈레톤 (Spring Boot WebFlux)
- [x] Mosquitto 설정 초안

## 1. 로봇팔 1대 제작

- [ ] SO-101 조립, 서보 ID 설정
- [ ] STS 레지스터·에러 비트 실물 확인, 서보 읽기 주기 측정
- [ ] 캘리브레이션 절차와 저장 위치 (NVS 후보)
- [ ] 관절 한계·최대 속도 확정 (`arm.yaml` / `arm_config.h`)
- [ ] `dure-node` CLI로 실물 동작 확인 (MoveTo, StreamSetpoint, TIMEOUT, ESTOP)
- [ ] 미정 사항 정리: 위치 단위·loads 정규화, seq 재시작 처리, 테스트 벡터

## 2. 로봇팔 2대 이상 + 관제·제어 서버

- [ ] 제어 서버: Reliable 명령(MoveTo·Command), StreamSetpoint, 액션/서비스 인터페이스
- [ ] `protocol/fleet-mqtt` 설계 (토픽, ACL, 메시지)
- [ ] 관제 서버: MQTT 연동, 로봇 목록·상태, 작업 지시, WebSocket 대시보드
- [ ] 가상 로봇 + 실물 혼합 운용

## 3. 안정성 고도화

- [ ] 서보 무응답·과열 처리, 물리 비상정지 버튼
- [ ] 링크 품질 측정 (지연, 손실), 재연결
- [ ] 이력 저장, 로그

## 이후

- 원격조작·데이터 수집
- ML 정책 연동 (Python), LLM 인터페이스
- 다른 로봇 종류 (이동 로봇 등) → 공통점 추출
- 프레임워크 배포 (템플릿)
