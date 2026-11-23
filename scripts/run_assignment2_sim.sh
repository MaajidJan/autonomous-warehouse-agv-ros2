#!/bin/bash
set -e

export LIBGL_ALWAYS_SOFTWARE=1
export GAZEBO_MODEL_PATH=${GAZEBO_MODEL_PATH}:/usr/share/gazebo-11/models
export GAZEBO_RESOURCE_PATH=/usr/share/gazebo-11:${GAZEBO_RESOURCE_PATH}

mkdir -p /home/agv/.gazebo
printf '[geometry]\nx=0\ny=0\nwidth=1024\nheight=768\n\n[camera]\nshadows=false\nfps=30\n' > /home/agv/.gazebo/gui.ini 2>/dev/null || true

source /opt/ros/humble/setup.bash
if [ -f "/home/agv/agv_ws/install/setup.bash" ]; then
    source "/home/agv/agv_ws/install/setup.bash"
fi

echo "Launching Assignment #02 Simulation Stack (Headless)..."
exec ros2 launch agv_bringup assignment2.launch.py gui:=false
