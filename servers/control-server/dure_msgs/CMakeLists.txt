cmake_minimum_required(VERSION 3.16)
project(dure_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# 인터페이스는 그것을 쓰는 단계를 만들 때 더한다 (servers/control-server/README.md의 단계)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/NodeState.msg"
  "msg/Setpoint.msg"
  "srv/Command.srv"
  "action/MoveTo.action"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
