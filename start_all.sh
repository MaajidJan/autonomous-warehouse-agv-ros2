#!/bin/bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "=========================================================================="
echo "      AUTONOMOUS WAREHOUSE AGV MVP - UNIFIED NATIVE SYSTEM BRINGUP        "
echo "=========================================================================="
echo " High-Performance Subsystems Launching:"
echo "   [1] Gazebo Headless 1000Hz Physics Engine (Zero OpenGL Overhead)"
echo "   [2] Robot State Publisher (URDF Kinematics & TF Tree)"
echo "   [3] Extended Kalman Filter (robot_localization EKF at 50 Hz)"
echo "   [4] Navigation2 Stack (Smac Planner 2D + MPPI Controller + Costmaps)"
echo "   [5] AMCL Probabilistic Particle Localization"
echo "   [6] YOLOv8 Perception & LiDAR Azimuth Safety Fusion"
echo "   [7] ArUco Precision Visual Servoing Docking Server"
echo "   [8] High-Performance Native C++ Industrial Mission Control Station"
echo "=========================================================================="

# Check launch mode arguments
USE_GAZEBO="True"
USE_RVIZ="False"

if [ "$1" == "headless" ] || [ "$1" == "fast" ]; then
    USE_GAZEBO="False"
    USE_RVIZ="False"
    echo " Mode: Headless Physics + Native C++ Mission Control Station Only"
elif [ "$1" == "full" ] || [ "$1" == "all" ]; then
    USE_GAZEBO="True"
    USE_RVIZ="True"
    echo " Mode: Complete Studio (Gazebo 3D Simulation + RViz2 + Native C++ Mission Control)"
else
    USE_GAZEBO="True"
    USE_RVIZ="False"
    echo " Mode: Interactive Simulation (Gazebo 3D Simulation + Native C++ Mission Control Station)"
fi

# Cleanup any stale containers
docker rm -f agv_dev_container 2>/dev/null || true

cd "${SCRIPT_DIR}/docker"

# Launch complete system inside container with optimized Gazebo resource paths
docker compose run --rm agv_dev /bin/bash -c "mkdir -p /home/agv/.gazebo && printf '[geometry]\nx=0\ny=0\nwidth=1024\nheight=768\n\n[camera]\nshadows=false\nfps=30\n' > /home/agv/.gazebo/gui.ini; source /usr/share/gazebo/setup.bash 2>/dev/null || true; source /home/agv/agv_ws/install/setup.bash && ros2 launch agv_bringup agv_complete.launch.py rviz:=${USE_RVIZ} gui:=${USE_GAZEBO} native_app:=True"

