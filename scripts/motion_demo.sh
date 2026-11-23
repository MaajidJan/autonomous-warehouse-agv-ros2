#!/bin/bash
# ==============================================================================
# Assignment #02 Motion Demonstration Shell Wrapper (Task 2)
# ==============================================================================
set -e

source /opt/ros/humble/setup.bash
if [ -f "/home/agv/agv_ws/install/setup.bash" ]; then
    source "/home/agv/agv_ws/install/setup.bash"
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
python3 "${SCRIPT_DIR}/motion_demo.py" "$@"
