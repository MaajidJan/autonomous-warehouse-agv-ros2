#!/bin/bash
set -e

source /opt/ros/humble/setup.bash
source /home/agv/agv_ws/install/setup.bash

echo "=== Launching Gazebo Simulation Server ==="
ros2 launch agv_sim warehouse_simulation.launch.py &
SIM_PID=$!

echo "Simulation PID: $SIM_PID. Waiting for Gazebo and ROS 2 nodes to initialize (20 seconds)..."
sleep 20

echo "=== Active ROS 2 Topics ==="
ros2 topic list

echo "=== Active ROS 2 Nodes ==="
ros2 node list

echo "=== Verifying /robot_description Topic ==="
ros2 topic info /robot_description

echo "=== Verifying /scan (LiDAR) ==="
ros2 topic info /scan || true
ros2 topic echo /scan --once | head -n 15 || true

echo "=== Verifying /odom (Differential Drive Wheel Odometry) ==="
ros2 topic info /odom || true
ros2 topic echo /odom --once | head -n 18 || true

echo "=== Verifying /imu/data (9-DOF Inertial Sensor) ==="
ros2 topic info /imu/data || true
ros2 topic echo /imu/data --once | head -n 15 || true

echo "=== Cleaning Up Processes ==="
kill -2 $SIM_PID 2>/dev/null || true
pkill -9 -f gzserver 2>/dev/null || true
pkill -9 -f gzclient 2>/dev/null || true
pkill -9 -f robot_state_publisher 2>/dev/null || true

echo "=== Simulation Verification Test Run Finished ==="
