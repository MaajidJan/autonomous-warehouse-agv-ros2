cmake_minimum_required(VERSION 3.8)
project(agv_mission_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets Core Gui)

include_directories(
  include
)

set(SOURCES
  src/main.cpp
  src/main_window.cpp
  src/warehouse_radar.cpp
)

set(HEADERS
  include/agv_mission_control/main_window.hpp
  include/agv_mission_control/warehouse_radar.hpp
)

add_executable(agv_mission_control_node
  ${SOURCES}
  ${HEADERS}
)

target_link_libraries(agv_mission_control_node
  Qt5::Widgets
  Qt5::Core
  Qt5::Gui
)

ament_target_dependencies(agv_mission_control_node
  rclcpp
  rclcpp_action
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  nav2_msgs
  tf2
  tf2_ros
  cv_bridge
)

install(TARGETS
  agv_mission_control_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

