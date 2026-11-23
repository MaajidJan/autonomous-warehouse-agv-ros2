#!/bin/bash
set -e

source /opt/ros/humble/setup.bash
source /home/agv/agv_ws/install/setup.bash

echo "=== Phase 2: Validating Robot URDF Kinematic Structure ==="
XACRO_PATH=$(ros2 pkg prefix agv_description)/share/agv_description/urdf/agv.urdf.xacro
echo "Processing Xacro: $XACRO_PATH"
xacro "$XACRO_PATH" > /tmp/agv_expanded.urdf

echo "Running check_urdf on expanded model:"
check_urdf /tmp/agv_expanded.urdf

echo "=== Kinematic Tree Validation Succeeded ==="

