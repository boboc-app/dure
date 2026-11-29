# control-server

제어 서버. ROS 2 (Jazzy) + C++. 여러 로봇의 실제 동작을 조율한다. 로봇 종류를 몰라도 동작해야 한다.

| 패키지 | 내용 |
|---|---|
| `dure_msgs` | ROS 인터페이스. `RobotState` (노드 State를 그대로 옮김, 관절 수는 배열 길이) |
| `dure_node_link` | 로봇 노드와의 UDP 링크 (`protocol/node-udp`). 하트비트, State 수신·발행, 비상정지 |

## 빌드

Ubuntu 24.04 + ROS 2 Jazzy, `libprotobuf-dev`, `protobuf-compiler`가 필요하다.

```bash
# 저장소 루트에서
source /opt/ros/jazzy/setup.bash
colcon build --base-paths servers/control-server
colcon test --base-paths servers/control-server && colcon test-result --verbose
source install/setup.bash
```

`dure_node_link`는 빌드할 때 `protocol/node-udp/node.proto`에서 C++ 코드를 생성한다 (경로는 CMake 변수 `DURE_PROTOCOL_DIR`로 바꿀 수 있다).

## 실행

```bash
# 터미널 1: 가상 로봇 3대 (tools)
dure-virtual-robot --count 3

# 터미널 2
ros2 launch dure_node_link node_link.launch.py      # config/virtual_fleet.yaml

# 터미널 3
ros2 topic echo /robot_1/state
ros2 topic pub --once /robot_2/estop std_msgs/msg/Empty "{}"
ros2 topic pub --once /estop_all std_msgs/msg/Empty "{}"
```

| 토픽 | 타입 | 방향 |
|---|---|---|
| `robot_<id>/state` | `dure_msgs/RobotState` | 발행 (State 수신마다, 링크가 끊기면 `link_alive: false` 한 번) |
| `robot_<id>/estop` | `std_msgs/Empty` | 구독 → 해당 노드에 EStop |
| `estop_all` | `std_msgs/Empty` | 구독 → 모든 노드에 EStop |

로봇 구성은 파라미터 `robot_ids`, `hosts`, `ports` (같은 길이의 배열)로 준다.

## 이후

- MoveTo·Command (Reliable 재전송, Ack 대기), StreamSetpoint 경로 → 액션/서비스
- 궤적, 원격조작, 데이터 기록
- 관제 서버와 MQTT 연동 (`protocol/fleet-mqtt`)
- ML 정책 실행 (Python 노드)
