#!/usr/bin/env bash
# ==============================================================================
# Performance & RTF Profiler
# Measures CPU per process and Gazebo Real-Time Factor (RTF) across:
#   1. assignment2.launch.py (Graded Assignment 2)
#   2. full_stack.launch.py (Extras / Autonomous Pipeline)
# Outputs to reports/evidence/v_perf_*.txt
# ==============================================================================

set -e
source /opt/ros/humble/setup.bash
if [ -f /home/agv/agv_ws/install/setup.bash ]; then
    source /home/agv/agv_ws/install/setup.bash
fi

EVIDENCE_DIR="/home/agv/AGV/reports/evidence"
mkdir -p "$EVIDENCE_DIR"

echo "================================================================================"
echo " PROFILING PROFILE 1: assignment2.launch.py (Headless gzserver only)"
echo "================================================================================"
ros2 launch agv_bringup assignment2.launch.py gui:=false rviz:=false > /tmp/p1.log 2>&1 &
P1_PID=$!
sleep 12

echo "Capturing CPU and RTF for assignment2..."
{
    echo "=== ASSIGNMENT2 PERFORMANCE PROFILE ==="
    echo "Date: $(date)"
    echo "--- Top 10 Processes by CPU ---"
    ps aux --sort=-%cpu | head -n 11
    echo ""
    echo "--- Gazebo RTF & Physics Statistics ---"
    timeout 4 gz stats || echo "gz stats timeout"
} > "$EVIDENCE_DIR/v_perf_assignment2.txt"

kill -INT "$P1_PID" || true
wait "$P1_PID" 2>/dev/null || true
sleep 4
echo "Profile 1 complete."

echo "================================================================================"
echo " PROFILING PROFILE 2: full_stack.launch.py (Headless, MPPI, Nav2, EKF)"
echo "================================================================================"
ros2 launch agv_bringup full_stack.launch.py gui:=false native_app:=false rviz:=false perception:=false > /tmp/p2.log 2>&1 &
P2_PID=$!
sleep 15

echo "Capturing CPU and RTF for full_stack..."
{
    echo "=== FULL STACK (HEADLESS) PERFORMANCE PROFILE ==="
    echo "Date: $(date)"
    echo "--- Top 12 Processes by CPU ---"
    ps aux --sort=-%cpu | head -n 13
    echo ""
    echo "--- Gazebo RTF & Physics Statistics ---"
    timeout 4 gz stats || echo "gz stats timeout"
} > "$EVIDENCE_DIR/v_perf_full_stack_headless.txt"

kill -INT "$P2_PID" || true
wait "$P2_PID" 2>/dev/null || true
sleep 4
echo "Profile 2 complete."
echo "Performance evidence written to $EVIDENCE_DIR/v_perf_*.txt"
