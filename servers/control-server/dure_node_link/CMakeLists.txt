cmake_minimum_required(VERSION 3.16)
project(dure_node_link)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(dure_msgs REQUIRED)
find_package(ZLIB REQUIRED)
# Protobuf가 CMake 설정 파일과 함께 설치되어 있으면 그것을 쓴다 (새 버전은 abseil 의존성이 거기 들어 있다).
# 없으면(Ubuntu 24.04의 libprotobuf-dev) CMake의 FindProtobuf를 쓴다
find_package(Protobuf CONFIG QUIET)
if(NOT Protobuf_FOUND)
  find_package(Protobuf REQUIRED)
endif()

# 프로토콜 코드는 단일 출처(protocol/node-udp/node.proto)에서 빌드할 때 만든다. 생성 코드는 커밋하지 않는다
set(NODE_PROTO_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../protocol/node-udp")
set(NODE_PROTO_OUT "${CMAKE_CURRENT_BINARY_DIR}/proto")
file(MAKE_DIRECTORY "${NODE_PROTO_OUT}")
add_custom_command(
  OUTPUT "${NODE_PROTO_OUT}/node.pb.cc" "${NODE_PROTO_OUT}/node.pb.h"
  COMMAND protobuf::protoc "--cpp_out=${NODE_PROTO_OUT}" "--proto_path=${NODE_PROTO_DIR}" node.proto
  DEPENDS "${NODE_PROTO_DIR}/node.proto"
  COMMENT "protoc: protocol/node-udp/node.proto"
  VERBATIM
)
# 생성 코드는 따로 묶어, 아래의 경고 옵션이 걸리지 않게 한다
add_library(node_proto STATIC "${NODE_PROTO_OUT}/node.pb.cc")
target_include_directories(node_proto SYSTEM PUBLIC "${NODE_PROTO_OUT}")
target_link_libraries(node_proto PUBLIC protobuf::libprotobuf)

# 노드 링크 ROS 노드. src/ 아래를 io → driver → service로 나누고, ROS는 main.cpp만 쓴다
add_executable(node_link
  src/main.cpp
  src/service/node_link.cpp
  src/driver/node_packet.cpp
  src/io/udp_socket.cpp
)
target_include_directories(node_link PRIVATE src)
target_compile_options(node_link PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(node_link PRIVATE
  node_proto
  ZLIB::ZLIB
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${std_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${dure_msgs_TARGETS}
)

install(TARGETS node_link DESTINATION lib/${PROJECT_NAME})

ament_package()
