cmake_minimum_required(VERSION 3.8)
project(agv_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LiftState.msg"
  "msg/PayloadState.msg"
  "action/LoadUnload.action"
  DEPENDENCIES builtin_interfaces action_msgs
)

ament_package()
