# robots/arm — SO-101 기반 로봇팔

| 디렉토리 | 내용 |
|---|---|
| `config/arm.yaml` | 로봇 종류 단위 설정 (관절 이름·서보 ID·한계·최대 속도). 가상 로봇과 제어 서버가 읽는다 |
| `firmware/` | ESP32-S3 노드 펌웨어 (PlatformIO + Arduino) |
| `ros/` | (이후) URDF, 런치 등 로봇팔 전용 ROS 2 패키지 |

## 하드웨어

- 보드: ESP32-S3 N16R8 (플래시 16MB, PSRAM 8MB 옥탈)
- 서보: Feetech STS3215 × 6 (관절 5 + 그리퍼), 버스 1 Mbps
- 배선과 부품: [`hardware/`](../../hardware/)

## 펌웨어

PlatformIO가 필요하다 (`pip install platformio`).

```bash
cd robots/arm/firmware
cp include/secrets.example.h include/secrets.h   # Wi-Fi 정보 입력
pio run -e esp32s3                # 빌드
pio run -e esp32s3 -t upload      # 업로드
pio device monitor                # 로그 (115200)
pio test -e native                # 하드웨어 없이 단위 테스트
```

빌드할 때 `protocol/node-udp/node.proto`에서 nanopb 코드를 자동 생성한다.

| 파일 | 내용 |
|---|---|
| `src/main.cpp` | Wi-Fi·UDP·서보 버스, 50 Hz 제어 주기 |
| `src/node_core.*` | 안전 상태 기계, 보간기, Reliable 중복 제거 (하드웨어 무관, 단위 테스트 대상) |
| `include/arm_config.h` | 관절 표(= `config/arm.yaml`), 캘리브레이션(임시), 서보 버스 핀 |
| `include/node_config.h` | robot_id, UDP 포트, 타임아웃, 제어 주기 |

`node_core.*`는 가상 로봇(`tools/dure_tools/virtual_robot/node.py`)과 같은 규칙을 따른다. 한쪽을 고치면 다른 쪽도 고친다.

로봇이 여러 대면 `platformio.ini`의 `build_flags`에 `-DDURE_ROBOT_ID=2`처럼 준다 (이후 NVS 저장으로 바꿀 후보).

## 아직 안 한 것

- 캘리브레이션 (영점·방향) 절차와 저장 위치
- 서보 무응답이 이어질 때의 처리 (지금은 `servo_errors` bit 8로 보고만)
- STS 레지스터 주소·에러 비트 실물 확인, 필요하면 sync read로 읽기 시간 단축
- 물리 비상정지 버튼
