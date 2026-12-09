cmake_minimum_required(VERSION 3.16)
project(dure_arm NONE)

find_package(ament_cmake REQUIRED)

# 코드는 없다. 설정·런치·모델만 설치한다
install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})

ament_package()
