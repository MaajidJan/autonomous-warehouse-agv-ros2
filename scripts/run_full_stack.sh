#!/usr/bin/env bash
# In-container: run full stack
# Usage: bash run_full_stack.sh [headless:=true|false] [rviz:=true|false]
set -e
source /opt/ros/humble/setup.bash
source /home/agv/agv_ws/install/setup.bash

export XDG_RUNTIME_DIR=/tmp/runtime-agv
mkdir -p /tmp/runtime-agv && chmod 700 /tmp/runtime-agv 2>/dev/null || true
export DISPLAY=${DISPLAY:-:0}
export QT_QPA_PLATFORM=xcb
export GAZEBO_MASTER_URI=http://localhost:11346
export IGN_PARTITION=agv_warehouse
export ROS_DOMAIN_ID=77
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
export GAZEBO_RESOURCE_PATH=/usr/share/gazebo-11:/home/agv/agv_ws/src/agv_sim
export GAZEBO_MODEL_PATH=/usr/share/gazebo-11/models:/home/agv/agv_ws/src/agv_sim/models:/home/agv/agv_ws/src/aws-robomaker-small-warehouse-world/models
export GAZEBO_MODEL_DATABASE_URI=""

HEADLESS=${1:-false}
RVIZ=${2:-false}
GUI="true"
NATIVE="true"
if [ "$HEADLESS" = "true" ]; then
  GUI="false"
  NATIVE="false"
fi
echo "[LAUNCH] full_stack.launch.py  gui:=$GUI  native_app:=$NATIVE  rviz:=$RVIZ"
exec ros2 launch agv_bringup full_stack.launch.py gui:=$GUI native_app:=$NATIVE rviz:=$RVIZ
