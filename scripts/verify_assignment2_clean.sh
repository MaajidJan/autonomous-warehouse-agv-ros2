#!/usr/bin/env bash
# ==============================================================================
# Assignment #02 Clean Verification Script
# Executes the strict compliance suite for Bahria Assignment #02
# Logs real evidence to reports/evidence/v_*.txt
# ==============================================================================

set -e
source /opt/ros/humble/setup.bash
if [ -f /home/agv/agv_ws/install/setup.bash ]; then
    source /home/agv/agv_ws/install/setup.bash
fi

EVIDENCE_DIR="/home/agv/AGV/reports/evidence"
mkdir -p "$EVIDENCE_DIR"

echo "=== STEP 0: Model URDF & SDF Compliance Verification ==="
URDF_PATH="/home/agv/AGV/agv_ws/src/agv_description/urdf/agv.urdf.xacro"
xacro "$URDF_PATH" > /tmp/agv_rendered.urdf
check_urdf /tmp/agv_rendered.urdf > "$EVIDENCE_DIR/v_check_urdf.txt" 2>&1 || true
gz sdf -p /tmp/agv_rendered.urdf > "$EVIDENCE_DIR/v_gz_sdf.txt" 2>&1 || true
echo "URDF check and SDF conversion captured."

echo "=== STEP 1: Launching assignment2.launch.py (Clean Headless) ==="
# Launch assignment2 in background
ros2 launch agv_bringup assignment2.launch.py gui:=false rviz:=false > /tmp/assignment2_run.log 2>&1 &
LAUNCH_PID=$!

echo "Waiting 12 seconds for Gazebo and ROS 2 nodes to initialize (PID: $LAUNCH_PID)..."
sleep 12

echo "=== STEP 2: Capturing Topics & Frequency ==="
ros2 topic list > "$EVIDENCE_DIR/v_topics.txt"
echo "Topic list captured."

# Measure topic frequencies for 6 seconds
timeout 6 ros2 topic hz /scan /camera/image_raw /imu/data /odom > "$EVIDENCE_DIR/v_hz.txt" 2>&1 || true
echo "Frequencies captured."

echo "=== STEP 3: Echoing Sensor Samples ==="
ros2 topic echo --once /scan > "$EVIDENCE_DIR/v_scan_sample.txt" 2>&1 || true
ros2 topic echo --once /imu/data > "$EVIDENCE_DIR/v_imu_sample.txt" 2>&1 || true
ros2 topic echo --once /camera/camera_info > "$EVIDENCE_DIR/v_camera_info.txt" 2>&1 || true
ros2 topic echo --once /odom > "$EVIDENCE_DIR/v_odom_sample.txt" 2>&1 || true
echo "Sensor samples captured."

echo "=== STEP 4: TF Tree & Authority Verification ==="
timeout 5 ros2 run tf2_ros tf2_monitor > "$EVIDENCE_DIR/v_tf2_monitor.txt" 2>&1 || true
timeout 3 ros2 run tf2_ros tf2_echo odom base_footprint > "$EVIDENCE_DIR/v_tf_echo_odom.txt" 2>&1 || true
timeout 3 ros2 run tf2_ros tf2_echo base_link laser_frame > "$EVIDENCE_DIR/v_tf_echo_laser.txt" 2>&1 || true
ros2 topic info /tf -v > "$EVIDENCE_DIR/v_tf_publishers.txt" 2>&1 || true

# Generate view_frames tree
cd "$EVIDENCE_DIR"
timeout 8 ros2 run tf2_tools view_frames || true
if [ -f frames.pdf ]; then
    mv frames.pdf v_tf_tree.pdf
fi
cd - > /dev/null

echo "=== STEP 5: Real-Time Factor (gz stats) ==="
timeout 3 gz stats > "$EVIDENCE_DIR/v_gz_stats.txt" 2>&1 || true

echo "=== STEP 6: Motion Demo & Pose Logging ==="
python3 /home/agv/AGV/scripts/motion_demo.py > "$EVIDENCE_DIR/v_motion_demo.txt" 2>&1 || true

echo "=== STEP 7: Clean Shutdown Verification ==="
echo "Sending SIGINT (Ctrl-C) to launch process $LAUNCH_PID..."
kill -INT "$LAUNCH_PID" || true
wait "$LAUNCH_PID" 2>/dev/null || true
sleep 3

# Capture launch log and check for shutdown errors
cp /tmp/assignment2_run.log "$EVIDENCE_DIR/v_assignment2_launch_exit.txt"
ERROR_COUNT=$(grep -c "ERROR" /tmp/assignment2_run.log || true)
TRACE_COUNT=$(grep -c "Traceback" /tmp/assignment2_run.log || true)

echo "Shutdown complete."
echo "Error count on exit: $ERROR_COUNT"
echo "Traceback count on exit: $TRACE_COUNT"
echo "All evidence written to $EVIDENCE_DIR/v_*"
