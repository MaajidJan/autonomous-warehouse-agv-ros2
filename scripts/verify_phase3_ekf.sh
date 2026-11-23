#!/bin/bash
set -e

source /opt/ros/humble/setup.bash
source /home/agv/agv_ws/install/setup.bash

echo "=== Launching Simulation + Extended Kalman Filter (EKF) ==="
# Launch master bringup (Simulation + EKF)
ros2 launch agv_bringup agv_master.launch.py &
MASTER_PID=$!

echo "Master PID: $MASTER_PID. Waiting for Gazebo and EKF to converge (20 seconds)..."
sleep 20

echo "=== Checking Filtered Odometry Topic Rate (/odometry/filtered) ==="
ros2 topic info /odometry/filtered || true
ros2 topic echo /odometry/filtered --once | head -n 20 || true

echo "=== Verifying Full TF Hierarchy ==="
ros2 run tf2_ros tf2_echo odom base_footprint --timeout 5 || true

echo "=== Cleaning Up Master Processes ==="
kill -2 $MASTER_PID 2>/dev/null || true
pkill -9 -f gzserver 2>/dev/null || true
pkill -9 -f gzclient 2>/dev/null || true
pkill -9 -f ekf_node 2>/dev/null || true
pkill -9 -f robot_state_publisher 2>/dev/null || true

echo "=== Phase 3 EKF Verification Complete ==="

