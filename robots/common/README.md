# robots/common

로봇 노드 펌웨어 공통 코드. PlatformIO 라이브러리(`firmware/library.json`, 이름 `dure-common`)로, 각 로봇 펌웨어가 `lib_deps = symlink://../../common/firmware`로 가져다 쓴다.

| 파일 | 내용 |
|---|---|
| `dure/node_protocol.*` | 노드 UDP 패킷 인코딩·디코딩 (nanopb + CRC), 메시지 부류 표 |
| `dure/crc32.*` | 표준 CRC-32 (`zlib.crc32`와 같음) |
| `dure/sts_bus.*` | Feetech STS 시리즈(STS3215) 시리얼 버스 드라이버 |
| `dure/byte_stream.h` | 서보 버스 바이트 스트림 추상화 + Arduino `HardwareSerial` 어댑터 |

`node.pb.h`는 이 라이브러리를 쓰는 펌웨어 프로젝트가 `custom_nanopb_protos`로 생성한다 (`robots/arm/firmware/platformio.ini` 참고).

로봇팔에서만 검증된 동작 로직(`NodeCore`)은 아직 `robots/arm/firmware/src/`에 있다. 두 번째 로봇 종류를 붙일 때 여기로 옮길지 정한다.
