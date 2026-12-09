# 로봇팔 ROS 패키지 (`dure_arm`)

[제어 서버](../../../servers/control-server/)에서 로봇팔(SO-101)에만 해당하는 것을 모은 ROS 2 패키지다. 코드는 없고 설정·모델·런치만 있다. 로봇 종류와 무관한 [노드 링크](../../../servers/control-server/)는 관절의 이름도 로봇의 모양도 모르므로, 그것을 여기서 준다.

| 파일 | 내용 |
|---|---|
| `config/joints.yaml` | 관절 이름. 노드 링크의 `joint_names` 파라미터로 들어간다 |
| `urdf/arm.urdf` | 로봇팔의 모델. 지금은 [어림 모델](#모델)이다 |
| `launch/arm.launch.xml` | 로봇팔 하나를 띄운다: 노드 링크와 `robot_state_publisher` |

로봇팔 펌웨어는 아직 제어 채널을 열지 않으므로, 지금은 [가상 로봇 노드](../../../tools/#virtual_nodepy)를 상대로만 확인했다.

## 실행

빌드는 [제어 서버의 빌드와 실행](../../../servers/control-server/#빌드와-실행)에 있다. 가상 로봇 노드를 띄워 둔 채로 한다.

```bash
source install/setup.bash
ros2 launch dure_arm arm.launch.xml host:=127.0.0.1 robot_id:=1
```

| 인자 | 기본값 | 뜻 |
|---|---|---|
| `host` | (필수) | 로봇팔 노드의 IP |
| `robot_id` | (필수) | 로봇팔 노드의 번호 (노드 UDP 프로토콜의 `robot_id`) |
| `robot` | `robot_1` | 로봇 이름. 네임스페이스(`/robot_1`)와 TF 프레임 이름의 앞머리(`robot_1/`)가 된다 |
| `port` | 47000 | 로봇팔 노드의 UDP 포트 |

| 뜨는 ROS 노드 | 하는 일 |
|---|---|
| `/robot_1/arm` | 노드 링크. 관절 이름을 받았으므로 `/robot_1/joint_states`도 낸다. 나머지 인터페이스는 [제어 서버 README](../../../servers/control-server/#ros-인터페이스)에 있다 |
| `/robot_1/robot_state_publisher` | ROS의 표준 노드. `joint_states`와 모델로 링크마다의 위치(TF)를 계산해 `/tf`에 내고, 모델을 `/robot_1/robot_description`에 낸다 |

```bash
ros2 topic echo --once /robot_1/joint_states
ros2 run tf2_ros tf2_echo robot_1/base_link robot_1/jaw_link   # 바닥에서 본 집게의 위치
```

```
header:
  stamp:
    sec: 1796793222
    nanosec: 231250444
  frame_id: ''
name:
- shoulder_pan
- shoulder_lift
- elbow_flex
- wrist_flex
- wrist_roll
- gripper
position:
- 0.10000000149011612
- 0.20000000298023224
- 0.30000001192092896
- 0.4000000059604645
- 0.5
- 0.6000000238418579
velocity: []
effort: []
```

`move_to`로 관절을 모두 0으로 보내면 `tf2_echo`가 [모델](#모델)의 영점 자세를 찍는다. 어깨만 90도 돌리면 팔 전체가 왼쪽(+y)으로 돈다.

```bash
ros2 action send_goal /robot_1/arm/move_to dure_msgs/action/MoveTo "{targets: [0, 0, 0, 0, 0, 0], duration_ms: 500}"
# - Translation: [0.205, 0.012, 0.226]
ros2 action send_goal /robot_1/arm/move_to dure_msgs/action/MoveTo "{targets: [1.5708, 0, 0, 0, 0, 0], duration_ms: 500}"
# - Translation: [-0.012, 0.205, 0.226]
```

- 로봇을 하나 더 띄울 때는 `robot`을 다르게 준다 (`robot:=robot_2 robot_id:=2 host:=...`). 토픽은 `/robot_2/...`로, TF 프레임은 `robot_2/...`로 따로 나온다
- 가상 로봇 노드의 관절 수가 6이 아니면(`--joints 2`) 링크가 `joint_states를 내지 않는다: joint_names는 6개인데 State의 관절은 2개다`를 찍고 `joint_states`를 내지 않는다
- 그림으로 보려면 RViz(`sudo apt install ros-jazzy-rviz2`)에서 Fixed Frame을 `robot_1/base_link`로 하고, RobotModel 표시를 더해 Description Topic을 `/robot_1/robot_description`, TF Prefix를 `robot_1`로 준다. **RViz로는 띄워 보지 않았다.** 위의 TF 값까지만 확인했다

## 관절

`config/joints.yaml`의 순서는 로봇 노드 설정의 관절 순서(`[joint1]`, `[joint2]`, ...)와 같아야 한다. 프로토콜의 `positions`·`targets` 배열이 그 순서이기 때문이다 ([로봇팔 노드 펌웨어의 설정](../firmware/#설정-파일)). 이름은 SO-101에서 흔히 쓰는 이름을 따랐고, `urdf/arm.urdf`의 관절 이름과 같아야 한다.

| 순서 | 이름 | 움직임 | 서보 ID |
|---|---|---|---|
| 1 | `shoulder_pan` | 어깨: 팔 전체를 좌우로 돌린다 | 1 |
| 2 | `shoulder_lift` | 어깨: 위팔을 앞뒤로 숙인다 | 2 |
| 3 | `elbow_flex` | 팔꿈치 | 3 |
| 4 | `wrist_flex` | 손목 굽힘 | 4 |
| 5 | `wrist_roll` | 손목 회전 | 5 |
| 6 | `gripper` | 집게 | 6 |

서보 ID는 [펌웨어 README](../firmware/#서보-id-정하기)의 "SO-101은 관절 순서대로 1~6"을 옮긴 것이다. 이 패키지는 서보 ID를 쓰지 않는다.

## 모델

`urdf/arm.urdf`는 관절이 어떻게 이어져 있는지만 옮긴 **어림 모델**이다.

- 길이는 어림값이고 모양은 원기둥과 상자다. 실물을 재거나 SO-101의 공개 URDF에서 옮긴 것이 아니다. 화면의 팔이 실제 팔과 같은 모양·크기로 보이려면 바꿔야 한다
- 관절 각도가 모두 0인 자세를 이렇게 두었다: 위팔은 똑바로 위, 아래팔과 손목·집게는 앞으로 수평, 집게는 닫힘. 로봇 노드 설정의 `zero`를 이 자세에 맞춰야 화면의 팔과 실제 팔이 같은 자세가 된다
- 도는 방향(+)은 축에 대한 오른손 법칙으로 적었다. 실제 서보가 도는 방향과 같은지는 실물로 확인하지 않았다. 펌웨어 설정에는 방향을 뒤집는 값이 없으므로, 다르면 여기의 축을 뒤집는다
- 한계(`limit`)는 형식을 채우는 값(±90°)이다. 실제 한계는 로봇 노드가 설정(`min`·`max`)으로 지킨다

## 아직 하지 않은 것

- 실물에 맞는 모델 (위 [모델](#모델))
- 로봇 구성: `robot_state_publisher`는 로봇 전체의 것인데, 지금은 로봇이 로봇팔 하나뿐이라고 보고 이 런치가 함께 띄운다. 로봇 노드가 여럿인 로봇(로봇팔 + 주행부)을 만들 때 로봇 단위의 런치와 모델로 옮긴다 ([제어 서버 README](../../../servers/control-server/#아직-정하지-않은-것))
