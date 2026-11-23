cmake_minimum_required(VERSION 3.8)
project(agv_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY worlds launch models
  DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*"
  PATTERN ".gitkeep" EXCLUDE
)

install(
  PROGRAMS scripts/sim_realism_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

