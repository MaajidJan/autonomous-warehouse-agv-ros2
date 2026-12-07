#!/bin/bash
set -e

# Source ROS 2 Humble Underlay
source /opt/ros/humble/setup.bash

# Source Local AGV Workspace Overlay if compiled
if [ -f "/home/agv/agv_ws/install/setup.bash" ]; then
    source "/home/agv/agv_ws/install/setup.bash"
fi

# Ensure CycloneDDS is default for low-latency ROS 2 communication
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# Clean 0700 XDG runtime directory for Qt5 / RViz2 / Gazebo GUI
export XDG_RUNTIME_DIR=/tmp/runtime-agv
mkdir -p /tmp/runtime-agv && chmod 700 /tmp/runtime-agv 2>/dev/null || true
export QT_QPA_PLATFORM=xcb

# Configure Gazebo 11 Offline Asset & Shader Resolution Paths
export GAZEBO_RESOURCE_PATH=/usr/share/gazebo-11:/home/agv/agv_ws/src/agv_sim
export GAZEBO_MODEL_PATH=/usr/share/gazebo-11/models:/home/agv/agv_ws/src/agv_sim/models:/home/agv/agv_ws/src/aws-robomaker-small-warehouse-world/models
export GAZEBO_MODEL_DATABASE_URI=""

exec "$@"
