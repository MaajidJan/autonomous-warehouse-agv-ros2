#!/usr/bin/env bash
# In-container: run only assignment2 (graded minimal stack)
# Usage: bash run_assignment2.sh [gui:=true|false] [rviz:=true|false]
set -e
source /opt/ros/humble/setup.bash
source /home/agv/agv_ws/install/setup.bash
GUI=${1:-false}
RVIZ=${2:-false}
echo "[LAUNCH] assignment2.launch.py  gui:=$GUI  rviz:=$RVIZ"
ros2 launch agv_bringup assignment2.launch.py gui:=$GUI rviz:=$RVIZ
