#!/usr/bin/env bash
# In-container: run all verifications and produce evidence files
# MUST be run inside agv_dev_container with the workspace already built.
set -e
source /opt/ros/humble/setup.bash
source /home/agv/agv_ws/install/setup.bash

EVIDENCE="/home/agv/AGV/reports/evidence"
mkdir -p "$EVIDENCE"
PASS=0; FAIL=0

check() {
  local name=$1; shift
  if "$@" > /dev/null 2>&1; then
    echo "PASS  $name"; PASS=$((PASS+1))
  else
    echo "FAIL  $name"; FAIL=$((FAIL+1))
  fi
}

# --- Env ---
echo "=== ENVIRONMENT ===" | tee "$EVIDENCE/v_env.txt"
ros2 --version >> "$EVIDENCE/v_env.txt" 2>&1
gazebo --version 2>&1 | head -1 >> "$EVIDENCE/v_env.txt"
python3 --version >> "$EVIDENCE/v_env.txt"
nproc >> "$EVIDENCE/v_env.txt"
free -m >> "$EVIDENCE/v_env.txt"
echo "PASS  v_env.txt written"

# --- URDF ---
xacro /home/agv/agv_ws/src/agv_description/urdf/agv.urdf.xacro > /tmp/agv.urdf
check "check_urdf" check_urdf /tmp/agv.urdf
check_urdf /tmp/agv.urdf > "$EVIDENCE/v_check_urdf.txt" 2>&1 || true
gz sdf -p /tmp/agv.urdf > "$EVIDENCE/v_gz_sdf.txt" 2>&1 || true

# --- Launch + verify ---
echo "=== Launching assignment2 (headless, 20s) ==="
xvfb-run -a ros2 launch agv_bringup assignment2.launch.py gui:=false rviz:=false \
  > /tmp/a2_launch.log 2>&1 &
LPID=$!
sleep 20

ros2 topic list > "$EVIDENCE/v_topics.txt" 2>&1 || true
check "/scan_exists"      grep -q "/scan"      "$EVIDENCE/v_topics.txt"
check "/odom_exists"      grep -q "/odom"      "$EVIDENCE/v_topics.txt"
check "/imu_data_exists"  grep -q "/imu/data"  "$EVIDENCE/v_topics.txt"

echo "=== Topic Frequencies ===" > "$EVIDENCE/v_hz.txt"
timeout 5 ros2 topic hz /scan    >> "$EVIDENCE/v_hz.txt" 2>&1 || true
timeout 5 ros2 topic hz /imu/data >> "$EVIDENCE/v_hz.txt" 2>&1 || true
timeout 5 ros2 topic hz /odom    >> "$EVIDENCE/v_hz.txt" 2>&1 || true

ros2 topic echo --once /scan     > "$EVIDENCE/v_scan_sample.txt"  2>&1 || true
ros2 topic echo --once /imu/data > "$EVIDENCE/v_imu_sample.txt"   2>&1 || true
ros2 topic echo --once /odom     > "$EVIDENCE/v_odom_sample.txt"  2>&1 || true
ros2 topic echo --once /camera/camera_info > "$EVIDENCE/v_camera_info.txt" 2>&1 || true

ros2 topic info /tf -v > "$EVIDENCE/v_tf_publishers.txt" 2>&1 || true
timeout 5 ros2 run tf2_ros tf2_monitor > "$EVIDENCE/v_tf2_monitor.txt" 2>&1 || true
timeout 3 ros2 run tf2_ros tf2_echo odom base_footprint > "$EVIDENCE/v_tf_echo_odom.txt" 2>&1 || true
timeout 3 ros2 run tf2_ros tf2_echo base_link laser_frame > "$EVIDENCE/v_tf_echo_laser.txt" 2>&1 || true

PUB_COUNT=$(grep -c "Node name:" "$EVIDENCE/v_tf_publishers.txt" || echo 0)
check "single_odom_tf_publisher" test "$PUB_COUNT" -eq 2

cd "$EVIDENCE"
timeout 8 ros2 run tf2_tools view_frames || true
[ -f frames.pdf ] && mv frames.pdf v_tf_tree.pdf || true
cd -

python3 /home/agv/AGV/scripts/motion_demo.py > "$EVIDENCE/v_motion_demo.txt" 2>&1 || true
check "motion_demo_runs" grep -q "Motion Demonstration Completed" "$EVIDENCE/v_motion_demo.txt"

# Shutdown
kill -INT $LPID 2>/dev/null || true
sleep 5
pkill -9 -f gzserver 2>/dev/null || true
cp /tmp/a2_launch.log "$EVIDENCE/v_assignment2_launch_exit.txt" 2>/dev/null || true

ERR=$(grep -c "ERROR" /tmp/a2_launch.log 2>/dev/null || echo 0)
TRC=$(grep -c "Traceback" /tmp/a2_launch.log 2>/dev/null || echo 0)
check "clean_shutdown_no_traceback" test "$TRC" -eq 0

echo ""
echo "============================================"
echo "  VERIFICATION SUMMARY: PASS=$PASS  FAIL=$FAIL"
echo "============================================"
[ $FAIL -eq 0 ] && exit 0 || exit 1
