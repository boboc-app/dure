cmake_minimum_required(VERSION 3.16)
project(dure_node_link)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(dure_msgs REQUIRED)
find_package(Protobuf REQUIRED)
find_package(ZLIB REQUIRED)

# 단일 출처의 .proto에서 C++ 코드를 생성한다
set(DURE_PROTOCOL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../protocol" CACHE PATH "저장소의 protocol/ 경로")
get_filename_component(DURE_PROTOCOL_DIR "${DURE_PROTOCOL_DIR}" ABSOLUTE)
set(NODE_PROTO "${DURE_PROTOCOL_DIR}/node-udp/node.proto")
if(NOT EXISTS "${NODE_PROTO}")
  message(FATAL_ERROR "node.proto를 찾을 수 없습니다: ${NODE_PROTO} (-DDURE_PROTOCOL_DIR=... 로 지정)")
endif()

set(PROTO_OUT "${CMAKE_CURRENT_BINARY_DIR}/proto")
file(MAKE_DIRECTORY "${PROTO_OUT}")
add_custom_command(
  OUTPUT "${PROTO_OUT}/node.pb.cc" "${PROTO_OUT}/node.pb.h"
  COMMAND ${Protobuf_PROTOC_EXECUTABLE} --cpp_out=${PROTO_OUT} -I ${DURE_PROTOCOL_DIR}/node-udp ${NODE_PROTO}
  DEPENDS "${NODE_PROTO}"
  COMMENT "protoc: node.proto"
)
add_library(node_udp_proto STATIC "${PROTO_OUT}/node.pb.cc")
set_target_properties(node_udp_proto PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(node_udp_proto PUBLIC "${PROTO_OUT}")
target_link_libraries(node_udp_proto PUBLIC protobuf::libprotobuf)

# ROS에 의존하지 않는 링크 코어 (코덱 + UDP)
add_library(node_link_core STATIC src/codec.cpp src/node_link.cpp)
set_target_properties(node_link_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(node_link_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(node_link_core PUBLIC node_udp_proto ZLIB::ZLIB)

add_executable(node_link_node src/node_link_node.cpp)
target_link_libraries(node_link_node node_link_core rclcpp::rclcpp
  ${std_msgs_TARGETS} ${dure_msgs_TARGETS})

install(TARGETS node_link_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_codec test/test_codec.cpp)
  target_link_libraries(test_codec node_link_core)
endif()

ament_package()
