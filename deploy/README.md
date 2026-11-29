# deploy

개발·운영 배포 설정. 지금은 MQTT 브로커(Mosquitto)만 있다.

## Mosquitto

관제 서버와 제어 서버 사이의 브로커 1대. 토픽 접두어와 ACL(`mosquitto/acl`)로 구역을 나눈다.

처음 한 번 계정 파일을 만든다 (`mosquitto/passwd`는 커밋하지 않는다).

```bash
touch mosquitto/passwd
docker run --rm -v "$PWD/mosquitto:/m" eclipse-mosquitto:2 mosquitto_passwd -b /m/passwd dashboard <비밀번호>
docker run --rm -v "$PWD/mosquitto:/m" eclipse-mosquitto:2 mosquitto_passwd -b /m/passwd control <비밀번호>
docker run --rm -v "$PWD/mosquitto:/m" eclipse-mosquitto:2 mosquitto_passwd -b /m/passwd debug <비밀번호>
```

```bash
docker compose up -d
```

## 이후

- 관제 서버·제어 서버 컨테이너 (제어 서버는 로봇과 같은 LAN에서 UDP를 써야 하므로 `network_mode: host` 후보)
- 상태·이력 저장소
