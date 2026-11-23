#!/bin/bash
set -e

source /opt/ros/humble/setup.bash
cd /home/agv/agv_ws

echo "=== Building Autonomous AGV ROS 2 Workspace ==="
colcon build --symlink-install

echo "=== Sourcing Workspace Overlay ==="
source install/setup.bash

echo "=== Verifying Package Installation ==="
ros2 pkg list | grep agv_

echo "=== Build Complete Successfully ==="

