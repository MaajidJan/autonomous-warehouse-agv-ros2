#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash
source /home/agv/agv_ws/install/setup.bash

echo "[Phase C Test] Starting AGV Cargo & Lift Supervisor node..."
ros2 run agv_docking agv_cargo_node &
CARGO_PID=$!

cleanup() {
    echo "[Phase C Test] Terminating AGV Cargo node (PID $CARGO_PID)..."
    kill -TERM "$CARGO_PID" 2>/dev/null || true
    wait "$CARGO_PID" 2>/dev/null || true
}
trap cleanup EXIT

sleep 2

echo "[Phase C Test] Launching Phase C Verification Test Suite..."
python3 /home/agv/AGV/scripts/verify_phase_c.py

echo "[Phase C Test] Completed successfully!"
