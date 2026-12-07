#!/usr/bin/env bash
# In-container: run only assignment2 (graded minimal stack)
# Usage: bash run_assignment2.sh [gui:=true|false] [rviz:=true|false]
set -e
source /opt/ros/humble/setup.bash
source /home/agv/agv_ws/install/setup.bash

export XDG_RUNTIME_DIR=/tmp/runtime-agv
mkdir -p /tmp/runtime-agv && chmod 700 /tmp/runtime-agv 2>/dev/null || true
export DISPLAY=${DISPLAY:-:0}
export QT_QPA_PLATFORM=xcb
export GAZEBO_RESOURCE_PATH=/usr/share/gazebo-11:/home/agv/agv_ws/src/agv_sim
export GAZEBO_MODEL_DATABASE_URI=""

GUI=${1:-false}
RVIZ=${2:-false}
echo "[LAUNCH] assignment2.launch.py  gui:=$GUI  rviz:=$RVIZ"
exec ros2 launch agv_bringup assignment2.launch.py gui:=$GUI rviz:=$RVIZ
