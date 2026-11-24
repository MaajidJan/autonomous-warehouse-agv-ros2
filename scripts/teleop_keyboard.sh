#!/bin/bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}/docker"

echo "=========================================================================="
echo "          AUTONOMOUS WAREHOUSE AGV - MANUAL TELEOPERATION CONSOLE         "
echo "=========================================================================="
echo "Controls:"
echo "   i : Drive Forward        k : Stop           j : Rotate Counter-Clockwise"
echo "   , : Drive Backward       l : Rotate CW      u : Turn Left Forward"
echo "   o : Turn Right Forward   m : Turn Left Back . : Turn Right Back"
echo "   q / z : Increase / Decrease Max Linear Speed"
echo "   w / x : Increase / Decrease Max Angular Speed"
echo "=========================================================================="

docker compose run --rm agv_dev /bin/bash -c "source /home/agv/agv_ws/install/setup.bash && ros2 run teleop_twist_keyboard teleop_twist_keyboard"

