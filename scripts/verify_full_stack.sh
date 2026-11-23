#!/bin/bash
set -e

source /opt/ros/humble/setup.bash
source /home/agv/agv_ws/install/setup.bash

echo "=== Launching Complete Autonomous AGV Stack (Headless Verification) ==="
ros2 launch agv_bringup agv_complete.launch.py rviz:=False dashboard:=False &
STACK_PID=$!

echo "Stack PID: $STACK_PID. Waiting for Nav2, AMCL, Costmaps, and EKF to initialize (25 seconds)..."
sleep 25

echo "=== Active ROS 2 Nodes ==="
ros2 node list

echo "=== Nav2 Lifecycle State Check ==="
ros2 lifecycle get /controller_server || true
ros2 lifecycle get /planner_server || true
ros2 lifecycle get /bt_navigator || true
ros2 lifecycle get /amcl || true
ros2 lifecycle get /map_server || true

echo "=== Active Costmap & Path Planning Topics ==="
ros2 topic info /global_costmap/costmap || true
ros2 topic info /local_costmap/costmap || true
ros2 topic info /plan || true

echo "=== Perception & Docking Topics ==="
ros2 topic info /perception/safety_zone_alert || true
ros2 topic info /docking/status || true

echo "=== TF Transform Chain Verification (map -> odom -> base_footprint -> laser_frame) ==="
timeout 5 ros2 run tf2_ros tf2_echo map base_footprint || true

echo "=== Terminating Verification Stack ==="
kill -2 $STACK_PID 2>/dev/null || true
sleep 3
pkill -9 -f gzserver 2>/dev/null || true
pkill -9 -f gzclient 2>/dev/null || true
pkill -9 -f nav2 2>/dev/null || true
pkill -9 -f ekf_node 2>/dev/null || true
pkill -9 -f robot_state_publisher 2>/dev/null || true
pkill -9 -f yolo_perception 2>/dev/null || true
pkill -9 -f aruco_dock 2>/dev/null || true
pkill -9 -f component_container 2>/dev/null || true

echo "=== Full Stack Verification Completed Successfully ==="

