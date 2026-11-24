#!/usr/bin/env bash
# In-container: run full stack
# Usage: bash run_full_stack.sh [headless:=true|false]
set -e
source /opt/ros/humble/setup.bash
source /home/agv/agv_ws/install/setup.bash
HEADLESS=${1:-false}
GUI="true"
NATIVE="true"
if [ "$HEADLESS" = "true" ]; then
  GUI="false"
  NATIVE="false"
fi
echo "[LAUNCH] full_stack.launch.py  gui:=$GUI  native_app:=$NATIVE"
if [ "$HEADLESS" = "true" ]; then
  exec xvfb-run -a ros2 launch agv_bringup full_stack.launch.py gui:=false native_app:=false rviz:=false
else
  exec ros2 launch agv_bringup full_stack.launch.py gui:=true native_app:=true rviz:=false
fi
