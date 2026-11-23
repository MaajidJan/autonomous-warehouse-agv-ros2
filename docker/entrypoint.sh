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

# Source Gazebo setup for shader libraries and model assets
source /usr/share/gazebo/setup.bash 2>/dev/null || true

# Configure Gazebo Asset Resolution Paths
export GAZEBO_MODEL_PATH=${GAZEBO_MODEL_PATH}:/home/agv/agv_ws/src/aws-robomaker-small-warehouse-world/models:/usr/share/gazebo-11/models
export GAZEBO_RESOURCE_PATH=/usr/share/gazebo-11:${GAZEBO_RESOURCE_PATH}:/home/agv/agv_ws/src/aws-robomaker-small-warehouse-world/worlds

exec "$@"
