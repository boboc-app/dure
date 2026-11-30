# config

로봇 노드의 설정 파일. 보드 플래시의 파일 시스템(LittleFS)에 INI 파일을 올려 두고 부팅 때 읽는다. 펌웨어 하나로 여러 로봇을 돌리고, robot_id·접속 정보처럼 로봇마다 다른 값은 설정 파일로 준다. 로봇 종류와 무관한 PlatformIO 라이브러리다.

## 쓰는 법

로봇 펌웨어 프로젝트의 `platformio.ini`:

```ini
board_build.filesystem = littlefs
lib_extra_dirs = ../../common/firmware
```

프로젝트의 `data/` 폴더 내용이 파일 시스템 이미지가 된다.

```bash
pio run -t uploadfs      # data/ → 보드 (펌웨어 업로드와 별개)
```

코드에서는 `DeviceConfig`를 하나 만들어 쓰는 모듈에 넘긴다. 각 모듈이 처음 필요할 때 `load()`를 부르고, 자기 섹션만 읽고 값 검사도 스스로 한다.

```cpp
DeviceConfig config("/config.ini");  // data/config.ini
```

## 형식 (`ini_file`)

```ini
; 주석 (# 도 된다)
[section]
key = value
```

- 주석은 줄 전체로만 쓴다. 값 뒤에 붙인 `;` `#`은 값의 일부다 (비밀번호에 들어갈 수 있어서)
- 키·값의 앞뒤 공백은 지운다. 따옴표는 해석하지 않는다
- 같은 키가 여러 번 나오면 마지막 값을 쓴다
- CRLF 줄바꿈과 UTF-8 BOM을 허용한다
- 파일은 2048바이트, 항목은 32개까지

## 실패할 때

파일 시스템이 없거나, 파일이 없거나, 형식이 틀리면 `load()`가 false를 돌려주고 이유(틀린 줄 번호 포함)를 시리얼로 출력한다. 파일 시스템을 포맷하지는 않는다. 설정을 쓰는 모듈은 이때 시작하지 않으므로, 노드는 명령을 받지 못한 채 움직이지 않는다.
