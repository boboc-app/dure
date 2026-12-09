# 제어 서버 (ROS 2)

2026-12-09에 쓴 **초안**이다. ROS 쪽을 어떤 모양으로 만들지와 만드는 순서를 적었고, 구현은 [단계](#단계)를 하나씩 따라가며 한다. 지금은 단계 여섯을 모두 만들었다: 로봇 노드의 상태를 ROS 토픽으로 내고, 비상정지를 걸고, 명령(토크, 비상정지 해제)·연속 목표값·지점 간 이동을 보내고, 관절 위치를 표준 메시지(`joint_states`)로 낸다 ([빌드와 실행](#빌드와-실행)). 만들면서 맞지 않는 곳은 고친다.

제어 서버는 제어용 PC에서 도는 ROS 2 노드들을 묶어 부르는 이름이다. 제어 서버라는 프로그램이 따로 있지는 않다. ROS 노드마다 프로세스가 하나씩 뜨고, 런치 파일이 이들을 한꺼번에 띄운다. 그 가운데 로봇 노드와 [노드 UDP 프로토콜](../../protocol/node-udp/)로 주고받는 **노드 링크**를 먼저 만든다. 원격조작·궤적·데이터 기록·관제 연동은 노드 링크가 내놓는 ROS 인터페이스 위에 올린다.

> "노드"가 두 가지다. 이 문서에서 **로봇 노드**는 제어 서버와 직접 통신하는 칩(ESP32 펌웨어) 하나이고, **ROS 노드**는 ROS 2의 실행 단위다.
> **로봇**은 로봇 노드 하나 이상의 묶음이다 (예: 로봇팔 노드 + 주행부 노드). 묶는 일은 제어 서버가 한다.

```
제어 서버 = 아래 ROS 노드들 (저마다 프로세스 하나)
  (이후) 원격조작 · ML 정책 · 관제 브리지 · 기록          로봇 수와 무관하게 하나씩
       │ move_to, stream_setpoint, command, estop        ▲ state, joint_states, connected
       ▼                                                 │
  /robot_1/arm  (노드 링크) ── UDP (node-udp) ────▶ 로봇 1의 로봇팔 노드
  /robot_1/base (노드 링크) ── UDP ───────────────▶ 로봇 1의 주행부 노드 (이후)
  /robot_2/arm  (노드 링크) ── UDP ───────────────▶ 로봇 2 (가상 로봇도 같다)
```

## 빌드와 실행

지금은 로봇 노드가 보낸 State가 ROS 토픽으로 나오고, 토픽으로 비상정지를 걸고, 서비스로 풀고, 목표값을 흘려 보내거나 액션으로 목표를 주어 관절을 움직이는 데까지 볼 수 있다. 로봇팔 펌웨어는 아직 제어 채널을 열지 않으므로, 로봇 노드 자리에는 [가상 로봇 노드](../../tools/#virtual_nodepy)를 둔다.

Ubuntu 24.04에서 한다 (Windows는 WSL2). [ROS 2 Jazzy의 apt 저장소를 등록](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)한 뒤 설치한다.

```bash
sudo apt install ros-jazzy-ros-base python3-colcon-common-extensions libprotobuf-dev protobuf-compiler
```

저장소 루트에서 빌드한다. 산출물은 루트의 `build/`, `install/`, `log/`에 생기고 커밋하지 않는다 (`.gitignore`).

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths servers/control-server robots/arm/ros
```

터미널 셋을 열어 저장소 루트에서 하나씩 실행한다. 빌드와 `ros2` 명령은 Python venv를 켜지 않은 터미널에서 한다 (ROS는 시스템 Python을 쓴다).

```bash
# 터미널 1: 가상 로봇 노드 (tools/README.md의 준비를 마친 venv에서)
python tools/virtual_node.py

# 터미널 2: 노드 링크. 네임스페이스로 로봇을, ROS 노드 이름으로 부위를 준다 ("로봇 1의 팔")
source install/setup.bash
ros2 run dure_node_link node_link --ros-args -r __ns:=/robot_1 -r __node:=arm -p robot_id:=1 -p host:=127.0.0.1

# 터미널 3: 밖에서 들여다보기
source install/setup.bash
ros2 node list                            # /robot_1/arm
ros2 topic list                           # /robot_1/arm/connected, /robot_1/arm/state, /robot_1/arm/stream_setpoint, /robot_1/estop, ...
ros2 topic echo /robot_1/arm/connected    # data: true
ros2 topic echo /robot_1/arm/state

# 비상정지를 걸고 확인한 뒤 푼다 (kind 3 = ESTOP_RELEASE)
ros2 topic pub --once /robot_1/estop std_msgs/msg/Empty
ros2 topic echo --once --field safety_state /robot_1/arm/state               # 4 (ESTOP)
ros2 service call /robot_1/arm/command dure_msgs/srv/Command "{kind: 3}"     # acked=True, result=1 (OK)
ros2 topic echo --once --field safety_state /robot_1/arm/state               # 1 (IDLE)

# 연속 목표값을 초당 30번 보낸다 (Ctrl+C로 멈춘다). state의 positions가 목표로 옮겨 가고 safety_state는 2 (ACTIVE)가 된다
ros2 topic pub -r 30 /robot_1/arm/stream_setpoint dure_msgs/msg/Setpoint "{targets: [1.0, -1.0, 0.5, 0.0, 0.0, 0.0], duration_ms: 50}"

# 지점 간 이동: 1초에 걸쳐 목표로 간다. 가는 동안 위치가 피드백으로 나오고, 끝나면 outcome: 1 (ARRIVED), SUCCEEDED
ros2 action send_goal --feedback /robot_1/arm/move_to dure_msgs/action/MoveTo "{targets: [0.5, 0, 0, 0, 0, 0], duration_ms: 1000}"
```

노드 링크는 이렇게 찍고(시각은 뺐다), `state`에는 가상 로봇 노드가 보낸 값이 초당 50번 나온다 (`safety_state: 1`은 IDLE).

```
[INFO] [robot_1.arm]: robot_id=1, 로봇 노드 127.0.0.1:47000
[INFO] [robot_1.arm]: 로봇 노드와 연결됐다 (State 수신)
[WARN] [robot_1.arm]: 비상정지: EStop을 보낸다
[INFO] [robot_1.arm]: 비상정지가 걸렸다 (로봇 노드가 ESTOP을 알렸다)
[INFO] [robot_1.arm]: Command COMMAND_KIND_ESTOP_RELEASE(3): ACK_RESULT_OK
```

```
header:
  stamp:
    sec: 1796787648
    nanosec: 440482361
  frame_id: ''
robot_id: 1
node_timestamp_us: 13268916
safety_state: 1
cmd_id: 0
cmd_status: 0
positions:
- 0.10000000149011612
- 0.20000000298023224
  ...
```

| 해 보는 것 | 보이는 것 |
|---|---|
| 가상 로봇 노드를 끈다 (Ctrl+C) | 0.5초 뒤 링크가 `로봇 노드와 끊겼다`를 찍고 `connected`가 `false`가 된다. 다시 켜면 `true`로 돌아온다 |
| 링크를 `-p robot_id:=2`로 띄운다 | 가상 로봇 노드가 `버림 wrong_robot=...`으로 세고 State를 보내지 않는다. 링크는 연결되지 않는다 |
| 같은 로봇에 로봇 노드를 하나 더 붙인다: `python tools/virtual_node.py --port 47001 --robot-id 2 --joints 2`와 `ros2 run dure_node_link node_link --ros-args -r __ns:=/robot_1 -r __node:=base -p robot_id:=2 -p host:=127.0.0.1 -p port:=47001` | `/robot_1/base/state`가 따로 나온다 (관절 2개). 같은 실행 파일을 하나 더 띄운 것뿐이다 |
| 링크가 둘인 채로 비상정지를 건다: `ros2 topic pub --once -w 2 /robot_1/estop std_msgs/msg/Empty` | 두 링크가 저마다 EStop을 보내 두 로봇 노드가 모두 ESTOP이 된다. 네임스페이스가 다른 로봇(`/robot_2`)은 그대로다. `-w 2`는 구독자 둘이 다 붙은 뒤에 발행하라는 뜻이다 |
| 가상 로봇 노드를 끈 채 `command`를 부른다 | 약 0.6초 뒤 `acked=False`로 응답한다. 그동안 링크는 같은 cmd_id로 11번 보낸다 |
| 없는 종류로 부른다 (`"{kind: 9}"`) | 로봇 노드가 INVALID로 답한다 (`acked=True, result=3`) |
| 목표값을 보내는 동안 가상 로봇 노드의 출력을 본다 | `stream_setpoint=`만 늘고 `heartbeat=`는 멈춘다. 발행을 멈추면 Heartbeat가 다시 나간다 |
| 가상 로봇 노드를 끈 채 비상정지를 걸고, 조금 뒤 다시 켠다 | 링크가 `로봇 노드가 ESTOP을 알리지 않는다. 알릴 때까지 EStop을 계속 보내고, 다른 명령은 받지 않는다`를 찍는다. 그동안 `command`는 바로 `acked=False`, `move_to`는 `outcome: 4` (NO_ACK)다. 다시 켜면 가상 로봇 노드가 곧바로 `EStop을 받았다 → ESTOP 고정`을 찍고 `safety_state`가 4가 된다 |
| 비상정지를 건 채 목표값을 보낸다 | 가상 로봇 노드가 `무시 estop=...`으로 세고 움직이지 않는다 |
| 비상정지를 건 채 `move_to`를 보낸다 | 로봇 노드가 거부한다: `outcome: 2` (REJECTED), ABORTED |
| `move_to`의 관절 수를 다르게 준다 (`targets: [0.5, 0, 0]`) | `outcome: 3` (INVALID), ABORTED |
| 긴 `move_to`(`duration_ms: 5000`) 도중에 목표값이나 비상정지를 보낸다 | 목표값이면 `outcome: 6` (PREEMPTED), 비상정지면 `outcome: 5` (FAILED) |
| `robot_id`나 `host`를 빼고 띄운다 | `시작하지 못했다: 파라미터 robot_id: 1 이상의 정수가 필요하다`를 찍고 끝난다 |

### 로봇팔로 띄우기

터미널 2의 `ros2 run` 대신 로봇팔 패키지([`robots/arm/ros`](../../robots/arm/ros/))의 런치로 띄운다. 런치는 링크를 같은 이름(`/robot_1/arm`)으로 띄우면서 관절 이름을 넣어 주고, `robot_state_publisher`를 함께 띄운다. 위에서 해 본 것은 그대로 되고, 더해서 관절 위치가 표준 메시지(`/robot_1/joint_states`)로 나오고 로봇팔 모델에 맞춘 TF가 나온다.

```bash
# 터미널 2
source install/setup.bash
ros2 launch dure_arm arm.launch.xml host:=127.0.0.1 robot_id:=1

# 터미널 3
ros2 topic echo --once /robot_1/joint_states                      # name: shoulder_pan, ... / position: 0.1, ...
ros2 run tf2_ros tf2_echo robot_1/base_link robot_1/jaw_link      # 바닥에서 본 집게의 위치. move_to를 보내면 바뀐다
```

인자와 출력, 두 번째 로봇을 띄우는 법은 [로봇팔 ROS 패키지 README](../../robots/arm/ros/#실행)에 있다.

## 결정

| 항목 | 결정 | 이유 |
|---|---|---|
| 링크의 단위 | 로봇 노드 1개에 링크 ROS 노드 1개 | 로봇 노드가 늘면 같은 ROS 노드를 더 띄우면 되고, 노드 수가 코드에 들어가지 않는다 |
| 칩이 여러 개인 로봇 | 제어 서버와 직접 통신하는 칩은 저마다 로봇 노드다 (ID, 안전 집행, 링크가 따로). 로봇은 제어 서버에서 네임스페이스로 묶는다: 네임스페이스가 로봇이고(`/robot_1`) 링크 ROS 노드의 이름이 부위다(`arm`. 부위 이름은 로봇 구성이 정한다). 다른 칩에 유선으로 매달린 칩은 그 로봇 노드의 장치다 | 프로토콜과 펌웨어가 로봇의 구성을 몰라도 된다. 부위마다 펌웨어가 따로이고(`robots/{종류}`), 통신이 끊기면 칩마다 스스로 멈춘다. 매달린 칩은 서보처럼 펌웨어의 `io`·`driver`가 다루므로 서버에서는 보이지 않는다 |
| ROS 인터페이스 | 프로토콜 메시지를 그대로 옮긴다 (`dure_msgs`). 관절 수는 배열 길이다 | 서버는 로봇 종류를 몰라야 한다. 프로토콜이 이미 로봇 종류와 무관하게 설계되어 있다 |
| 표준 메시지 | `joint_states`만 낸다. `state`에서 만들고, 관절 이름은 파라미터로 받는다. 로봇 단위 토픽이라 링크마다 자기 관절만 담아 같은 토픽에 낸다 | RViz 같은 표준 도구가 쓴다. 로봇 모델(URDF)은 부위가 아니라 로봇 전체의 것이다. 관절 이름은 로봇 종류의 것이라 서버 코드에 두지 않는다 |
| TF 프레임 이름 | `<로봇>/<링크>` (`robot_1/base_link`). `robot_state_publisher`의 `frame_prefix`로 붙인다 | `/tf`는 로봇들이 같이 쓰는 토픽이라 이름으로 나눠야 한다 |
| ros2_control | 지금은 쓰지 않는다 | ros2_control은 주기마다 관절 값을 읽고 쓰는 모델이라, 로봇 노드가 보간하는 MoveTo와 Command·EStop·안전 상태가 들어갈 자리가 없다. 궤적 컨트롤러나 MoveIt이 필요해지면 링크 위에 얹는다 |
| 코드 계층 | 펌웨어와 같이 `io` → `driver` → `service`. ROS(rclcpp)는 `main`만 안다 | [설계 원칙](../../README.md#설계-원칙). 링크의 규칙을 ROS 없이 시험할 수 있다 |
| 프로토콜 코드 | 빌드할 때 `protocol/node-udp/node.proto`에서 protoc로 만든다 | 생성 코드는 커밋하지 않는다 |
| ROS 2 배포판 | Jazzy (Ubuntu 24.04의 LTS) 기준 | 배포판마다 거의 같은 것(rclcpp, rclcpp_action, 인터페이스 생성)만 쓰므로 다른 배포판으로 옮기기 쉽다 |
| 안전 | ROS 쪽은 안전을 보장하지 않는다 | 안전은 로봇 노드가 집행한다. 링크가 죽으면 Heartbeat가 끊겨 로봇 노드가 스스로 TIMEOUT으로 들어간다 |

## 구성

```
servers/control-server/      로봇 종류와 무관한 ROS 패키지
  dure_msgs/                 ROS 인터페이스 (msg, srv, action)
  dure_node_link/            노드 링크 (C++)
    src/main.cpp             ROS 노드. 파라미터, 토픽·서비스·액션 ↔ NodeLink
    src/service/node_link    NodeLink: 로봇 노드 1개와의 링크. 소켓을 갖고 전송 규칙을 맡는다
    src/driver/node_packet   데이터그램 ↔ Envelope (CRC-32, Protobuf)
    src/io/udp_socket        UDP 소켓
robots/arm/ros/              로봇팔 전용 ROS 패키지 (dure_arm): 관절 이름, 런치, URDF
```

- `dure_node_link`의 계층은 펌웨어 [`network`](../../robots/common/firmware/network/) 라이브러리(`udp_socket` / `node_packet` / `control_channel`)와 짝이다. 로봇 노드의 `ControlChannel` 맞은편이 `NodeLink`다
- `main`은 `NodeLink`만 안다. 소켓과 패킷 형식은 `NodeLink` 아래에 있고, `NodeLink` 아래로는 ROS에 의존하지 않는다
- `NodeLink`는 주고받은 내용을 Protobuf 메시지 그대로 올려 준다. ROS 메시지로 바꾸는 일은 `main`이 한다
- ROS 인터페이스는 제어 서버 안(ROS 노드 사이)의 것이라 `protocol/`이 아니라 여기 둔다. 다만 enum 값은 `node.proto`와 같게 두고, 어긋나면 빌드가 실패하게 한다 (`static_assert`)

## ROS 인터페이스

이름은 링크 ROS 노드의 것이다 (코드에서는 `~/state`, 실제 이름은 `/robot_1/arm/state`). `estop`과 `joint_states`만 로봇의 것이다 (`/robot_1/estop`). 한 로봇의 링크들이 같은 토픽을 쓴다.

| 이름 | 종류 | 타입 | 프로토콜 |
|---|---|---|---|
| `state` | 토픽 (발행) | `dure_msgs/msg/NodeState` | State를 받을 때마다 |
| `joint_states` | 토픽 (발행, 로봇 단위) | `sensor_msgs/msg/JointState` | State의 `positions`. `joint_names`가 있을 때만 |
| `connected` | 토픽 (발행) | `std_msgs/msg/Bool` | 링크 상태가 바뀔 때. 마지막 값을 유지한다 |
| `estop` | 토픽 (구독, 로봇 단위) | `std_msgs/msg/Empty` | EStop. 한 번 발행하면 그 로봇의 모든 로봇 노드에 간다 |
| `command` | 서비스 | `dure_msgs/srv/Command` | Command → Ack |
| `stream_setpoint` | 토픽 (구독) | `dure_msgs/msg/Setpoint` | StreamSetpoint |
| `move_to` | 액션 | `dure_msgs/action/MoveTo` | MoveTo → Ack → State의 `cmd_status` |

```
# msg/NodeState.msg: 로봇 노드 하나의 State 그대로
std_msgs/Header header      # stamp = 제어 서버가 받은 시각
uint32 robot_id             # Envelope.robot_id (로봇 노드의 번호)
uint64 node_timestamp_us    # Envelope.timestamp_us (로봇 노드 부팅 후 경과 시간)
uint8 safety_state          # SAFETY_STATE_* 상수
uint32 cmd_id               # 추적 중인 MoveTo (0 = 없음)
uint8 cmd_status            # CMD_STATUS_* 상수
float32[] positions         # [rad]
float32[] loads             # -1.0 ~ 1.0
uint32[] temps_c
uint32[] servo_errors

# msg/Setpoint.msg: StreamSetpoint 그대로
float32[] targets           # [rad]
uint32 duration_ms          # 보간 시간 (발행 주기의 약 1.5배)

# srv/Command.srv
uint8 kind                  # KIND_* 상수 (TORQUE_ON, TORQUE_OFF, ESTOP_RELEASE)
---
bool acked                  # false: Ack를 받지 못했다 (다시 보내기를 다 했거나, 비상정지를 걸어서 그만 보냈거나 보내지 않았다)
uint8 result                # RESULT_* 상수 (OK, REJECTED, INVALID)

# action/MoveTo.action
float32[] targets           # [rad]
uint32 duration_ms
---
uint8 outcome               # OUTCOME_* 상수: ARRIVED(1), REJECTED(2), INVALID(3), NO_ACK(4), FAILED(5), PREEMPTED(6), NOT_REACHED(7), LOST(8)
float32[] positions         # 끝났을 때의 위치 [rad]
---
float32[] positions         # 지금 위치 [rad]
```

- `estop`을 토픽으로 둔 이유: 프로토콜의 EStop에는 Ack가 없다. 걸렸는지는 `state`의 `safety_state`로 본다
- `estop`을 받으면 링크는 로봇 노드가 State로 ESTOP을 알릴 때까지 EStop을 계속 보낸다. 그래서 끊겨 있던 로봇 노드도 다시 붙으면 걸린다. 걸렸으면 `비상정지가 걸렸다`를, 0.5초(`link_timeout_ms`)가 지나도 걸리지 않으면 경고를 찍는다
- 비상정지를 거는 동안(ESTOP을 알릴 때까지)은 EStop만 보낸다. `stream_setpoint`는 버리고, `command`와 `move_to`는 보내지 않고 바로 끝낸다 (`acked = false`, NO_ACK). 풀려면 걸린 것을 확인한 뒤에 ESTOP_RELEASE를 보낸다
- `command`는 Ack가 오거나 재전송을 다 할 때까지 기다렸다가 응답한다 (임시값으로 약 0.6초: 처음 한 번에 50 ms 간격으로 10번 더). 여러 개가 겹쳐 오면 온 순서대로 하나씩 보내므로 뒤의 것은 그만큼 더 기다린다
- `kind`가 맞는 값인지는 링크가 보지 않는다. 그대로 보내고 로봇 노드의 판단(INVALID)을 돌려준다
- 비상정지를 걸면 그때까지 끝나지 않은 `command`는 `acked = false`로 끝난다. 줄에 남아 있던 ESTOP_RELEASE가 뒤늦게 나가 비상정지를 푸는 일을 막는다
- `joint_states`는 `position`만 채운다. `loads`는 토크가 아니라 비율이라 `effort`에 넣지 않는다. `header.stamp`는 `state`와 같이 State를 받은 시각이다. `joint_names`의 수가 State의 관절 수와 다르면 내지 않고 경고를 찍는다. 메시지 하나에는 그 로봇 노드의 관절만 들어 있고, 관절 이름은 한 로봇 안에서 겹치지 않아야 한다
- ESTOP 해제와 토크는 `command`라서 로봇 노드마다 따로 보낸다. 거는 것만 로봇 단위다
- `stream_setpoint`는 받는 대로 보내고, 밀렸으면 마지막 것만 보낸다. Ack가 없으므로 로봇 노드가 무시했는지(관절 수가 다르다, ESTOP 중이다)는 `state`로 본다. 관절이 프로토콜의 상한(8개)을 넘으면 링크가 보내지 않고 경고한다
- 표준 액션(`control_msgs/action/FollowJointTrajectory`)은 쓰지 않는다. 점 하나만 받는 반쪽 구현이 되기 때문이다. ros2_control을 얹을 때 함께 들어온다

### `move_to`의 흐름

1. 목표를 받으면 cmd_id를 매겨 MoveTo를 보내고, Ack가 올 때까지 다시 보낸다. 관절이 1~8개가 아닌 목표는 받지 않는다
2. Ack가 REJECTED·INVALID이거나 끝내 오지 않으면(NO_ACK) 그 결과로 끝낸다
3. Ack가 OK면, State의 `cmd_id`가 이 명령인 동안 `positions`를 피드백으로 낸다
4. `cmd_status`가 DONE이 되면 State의 위치가 목표에 들어왔는지 보고 결과를 정한다 (프로토콜: 도달 판단은 제어 서버가 한다). 모든 관절이 `reach_tolerance_rad` 안이면 ARRIVED다. 아니면 서보가 뒤따라올 시간(`reach_settle_ms`)을 준 뒤 NOT_REACHED로 끝낸다. FAILED·PREEMPTED는 그대로 결과가 된다
5. 진행 중에 새 목표가 오면 이전 목표를 대체한다 (로봇 노드의 규칙과 같다). 이전 목표는 PREEMPTED로 끝난다
6. State의 `cmd_id`가 다른 번호로 바뀌면 다른 MoveTo가 대체한 것으로 보고 PREEMPTED, 0이 되거나(로봇 노드가 다시 시작했다) 연결이 끊기면 LOST로 끝낸다
7. 취소 요청은 받지 않는다. 프로토콜에 정지 명령이 없다 ([아직 정하지 않은 것](#아직-정하지-않은-것))

성공(SUCCEEDED)은 ARRIVED뿐이고, 나머지는 ABORTED로 끝나며 이유는 `outcome`에 있다. 비상정지를 걸면 Ack를 받기 전의 목표와 거는 동안에 온 목표는 NO_ACK로 끝나고([`command`](#ros-인터페이스)와 같다), 움직이던 목표는 로봇 노드가 알리는 대로 끝난다.

## 링크가 맡는 전송 규칙

프로토콜의 [전송 규칙](../../protocol/node-udp/#전송-규칙-메시지-타입--부류-코드의-매핑-표로-관리)에서 제어 서버 쪽 몫이다. 모두 `NodeLink` 안에 둔다. 프로토콜의 메시지를 모두 다룬다.

| 부류 | 링크가 하는 일 |
|---|---|
| Stream (송신) | Heartbeat는 다른 패킷을 보내지 않은 채 주기가 지나면 보낸다. StreamSetpoint는 `stream_setpoint`를 받는 대로 보낸다 |
| Stream (수신) | State를 받아 올린다. 정해 둔 시간 동안 State가 없으면 끊긴 것으로 본다 |
| Reliable | cmd_id를 매기고(MoveTo와 Command가 같은 번호 공간), Ack가 올 때까지 다시 보낸다. 횟수를 넘기면 "Ack 없음". 한 번에 하나씩, 요청받은 순서대로 보낸다. 다시 보낼 때 cmd_id는 그대로이고 seq만 새로 매긴다. 기다리는 명령이 아닌 Ack는 버린다 |
| EStop | 받는 즉시 한 번, 이어서 짧은 간격으로 몇 번 더 보낸다 (모두 5번, 10 ms 간격). 그 뒤에도 State가 ESTOP을 알릴 때까지 Heartbeat 주기로 계속 보낸다 (EStop에는 Ack가 없다). 보내는 중에 또 받으면 처음부터 다시 센다. 5번을 다 보내고 ESTOP도 확인될 때까지 다른 패킷은 보내지 않는다: Heartbeat 자리는 EStop이 채우고, StreamSetpoint는 버리고, 끝나지 않은 Reliable 명령과 새로 온 Reliable 명령은 "Ack 없음"으로 끝낸다 |

수신 검사는 로봇 노드와 같은 순서로 한다: 길이 → CRC-32 → 디코딩 → `version`·`robot_id` → 방향(State, Ack만). 버린 데이터그램은 사유별로 센다.

## 파라미터

| 이름 | 기본값 | |
|---|---|---|
| `robot_id` | (필수) | 1 이상. 로봇 노드 설정의 `node.robot_id`. 로봇 노드마다 다르다 |
| `host` | (필수) | 로봇 노드 IP |
| `port` | 47000 | 로봇 노드 설정의 `control.port` (임시값) |
| `joint_names` | (없음) | 이 로봇 노드의 관절 이름 목록 (8개까지, 겹치지 않게). 로봇 종류의 ROS 패키지가 준다. 없으면 `joint_states`를 내지 않는다 |
| `heartbeat_period_ms` | 100 | 임시값 |
| `link_timeout_ms` | 500 | 임시값 |
| `reach_tolerance_rad` | 0.05 | `move_to`의 도달 판정: 관절마다 목표와 이만큼 안이어야 한다. 임시값 |
| `reach_settle_ms` | 500 | `move_to`의 도달 판정: 로봇 노드가 DONE을 알린 뒤 기다려 주는 시간. 임시값 |
| `retry_interval_ms`, `retry_count` | 50, 10 | Reliable: Ack가 없을 때 다시 보내는 간격과 횟수 (처음 보낸 것은 세지 않는다). 임시값 |

## 프로토콜에서 미정이라 가정한 것

[노드 UDP 프로토콜](../../protocol/node-udp/#아직-정하지-않은-것)이 아직 정하지 않은 항목 가운데, 이 초안이 기대고 있는 것이다. 프로토콜 문서는 고치지 않았다. 해당 단계를 만들 때 프로토콜 쪽에서 먼저 정한다.

| 항목 | 가정 |
|---|---|
| State·Ack 회신 주소 | 로봇 노드는 마지막으로 받은 유효한 패킷의 출발 주소로 보낸다. 링크는 소켓 하나로 보내고 받는다. 그래서 로봇 노드 하나에 링크는 하나만 붙인다 |
| `robot_id` | 로봇이 아니라 로봇 노드(칩)마다 다른 번호다. 로봇 번호와 부위는 프로토콜에 없고, 제어 서버의 런치가 정한다 |
| 배열의 자리 | `targets`·`positions`의 n번째는 로봇 노드 설정의 n번째 관절(`[joint<n>]`)이다. `joint_names`도 같은 순서다 |
| seq | 링크는 1부터 올려 보낸다. 받은 State의 seq로 걸러내는 일은 재시작 처리를 정한 뒤 넣는다 (펌웨어와 같다) |
| 중복 판정 | 로봇 노드는 마지막으로 적용한 cmd_id 하나와 그 Ack만 기억한다. 그래서 링크는 Reliable 명령을 겹쳐 보내지 않는다 |
| cmd_id의 시작값 | 링크를 띄울 때마다 다른 값(시각으로 만든 값)에서 시작한다. 로봇 노드는 링크가 재시작해도 앞선 cmd_id를 기억하므로, 1부터 다시 매기면 새 명령이 재전송으로 보여 적용되지 않을 수 있다 (`tools`와 같은 방식) |
| 움직이던 MoveTo에 비상정지가 걸렸을 때 | 로봇 노드가 `cmd_status`를 FAILED로 알린다고 본다 (가상 로봇 노드가 그렇게 한다). 링크는 로봇 노드가 알리는 대로 끝낼 뿐이라, 다르게 정해져도 링크는 그대로다 |
| EStop을 보내는 횟수와 간격 | 프로토콜은 "여러 번 연달아"까지만 정했다. 5번, 10 ms 간격으로 두고(`tools`의 예시와 같은 값), 그 뒤로는 확인될 때까지 Heartbeat 주기로 보낸다 |
| EStop이 걸렸는지 확인하는 법 | EStop에는 Ack가 없어 State의 `safety_state`가 ESTOP이면 걸린 것으로 본다. 로봇 노드는 어느 상태에서든(FAULT에서도) EStop을 받으면 ESTOP을 알린다고 본다. 그렇지 않은 상태가 있으면 링크는 EStop만 계속 보내게 된다 |
| 포트, 주기, 타임아웃 | 위 파라미터의 임시값 |

## 단계

한 번에 하나씩 만든다. 펌웨어는 지금 제어 채널을 열지 않고 State·Ack도 보내지 않으므로, 실물로 확인하려면 펌웨어 쪽 짝이 먼저 있어야 한다. 그전에는 같은 프로토콜을 쓰는 가상 로봇 노드([`tools/virtual_node.py`](../../tools/#virtual_nodepy))를 그 단계에 필요한 만큼만 키워 확인한다.

| 순서 | 만드는 것 | 필요한 짝 (가상 로봇 노드 또는 펌웨어) | 상태 |
|---|---|---|---|
| 1 | 패키지 뼈대(`dure_msgs`, `dure_node_link`)와 빌드. Heartbeat 송신, State 수신 → `state`, `connected` | State 송신 | 만듦 (가상 로봇 노드로 확인) |
| 2 | `estop` | EStop 수신 → ESTOP 고정 | 만듦 (가상 로봇 노드로 확인) |
| 3 | Reliable 전송, `command` | Command 처리, Ack 송신 | 만듦 (가상 로봇 노드로 확인) |
| 4 | `stream_setpoint` | StreamSetpoint 처리 | 만듦 (가상 로봇 노드로 확인) |
| 5 | `move_to` | MoveTo 처리, `cmd_status` 보고 | 만듦 (가상 로봇 노드로 확인) |
| 6 | `joint_states`, 로봇팔 ROS 패키지 (관절 이름, 런치, 로봇팔의 URDF) | | 만듦 (가상 로봇 노드로 확인. URDF는 어림 모델이고 RViz로는 보지 않았다) |

그 뒤: 두 번째 로봇 노드(주행부)를 붙일 때 로봇 구성(어느 로봇 노드들이 한 로봇인지, 부위를 어떻게 붙였는지: 런치와 로봇 전체 URDF), 원격조작 ROS 노드, 관제 브리지([`fleet-mqtt`](../../protocol/fleet-mqtt/) 설계 뒤), 기록(rosbag), ros2_control.

## 아직 정하지 않은 것

- MoveTo 취소: 프로토콜에 정지 명령이 없어 지금은 취소 요청을 받지 않는다. 지금 위치로 새 MoveTo를 보낼지, Command 종류를 더할지
- 링크가 재시작했을 때의 cmd_id: 지금은 시각으로 만든 값에서 시작해 앞선 번호와 겹치지 않게만 했다. 프로토콜의 seq 재시작 문제와 함께 정한다
- 도달 판정의 허용 오차와 기다리는 시간 (지금은 파라미터의 임시값)
- 로봇 노드의 주소를 아는 방법 (지금은 파라미터로 IP를 준다)
- 명령을 내는 쪽이 여럿일 때의 중재 (원격조작, 정책, MoveTo)
- 로봇 여러 대를 한 번에 세우는 비상정지
- 확인되지 않는 비상정지를 그만두는 방법: 지금은 로봇 노드가 ESTOP을 알릴 때까지 끝없이 보내고, 그만두려면 링크를 다시 띄워야 한다
- 비상정지 확인의 빈틈: 걸기 직전에 로봇 노드가 보낸 State(ESTOP)가 늦게 닿으면 걸린 것으로 잘못 본다 (풀자마자 다시 걸 때. 그래도 EStop 5번은 나간다). 막으려면 프로토콜에서 EStop의 확인 방법을 정해야 한다
- 프로토콜의 `robot_id`를 `node_id`로 바꿀지 (필드 번호는 그대로라 패킷은 같다). 두 번째 로봇 노드를 붙일 때 정한다
- 부위 사이의 연동: 한 로봇 노드가 FAULT·ESTOP일 때 같은 로봇의 다른 로봇 노드도 세울지. 제어 서버를 거치므로 보장은 되지 않는다. 보장이 필요하면 전원을 끊는 배선으로 한다
- 관절 위치가 아닌 명령(주행부의 속도 등): 프로토콜에 메시지를 더할 때 ROS 인터페이스도 함께 더한다
- 로봇 구성을 둘 곳: 부위(`robots/arm`, `robots/car`)를 조립한 로봇의 런치·URDF. 지금은 로봇이 로봇팔 하나뿐이라고 보고 로봇팔의 런치가 `robot_state_publisher`까지 띄운다
- 로봇팔의 모델: 지금 URDF는 길이를 어림한 모델이다. 실물에 맞는 모델로 바꾸고, 영점 자세와 도는 방향을 펌웨어 설정과 맞춰야 한다 ([로봇팔 ROS 패키지](../../robots/arm/ros/#모델))
- 로봇 단위의 상태 요약(모든 부위가 연결됐는지, 가장 나쁜 안전 상태)과 여러 부위에 걸친 명령(토크, ESTOP 해제)을 누가 맡을지: 관제 브리지, 또는 로봇마다 두는 ROS 노드
- 부위에 걸친 동시 동작: MoveTo의 "함께 도착"은 로봇 노드 하나 안에서만 지켜진다. 부위 사이는 제어 서버가 따로 보내므로 어긋날 수 있다
- 수신 통계와 서보 온도·에러를 내놓는 방법 (로그, 진단 토픽)
- 토픽 QoS
