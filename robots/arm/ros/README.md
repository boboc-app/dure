# robots/arm/ros

로봇팔 전용 ROS 2 패키지 자리 (아직 비어 있음).

이후 후보
- `dure_arm_description`: URDF / 메시 (RViz 표시, 이후 기구학)
- `dure_arm_bringup`: 로봇팔 구성용 런치·파라미터

로봇 종류와 무관한 제어 서버 패키지는 `servers/control-server/`에 둔다. 빌드는 함께 한다.

```bash
colcon build --base-paths servers/control-server robots
```
