#!/bin/bash
set -e

echo "=== Container Environment Verification ==="
echo "1. Checking ROS 2 Humble Environment:"
ros2 --help >/dev/null && echo "ROS 2 CLI is functional."
echo "ROS_DISTRO: $ROS_DISTRO"
echo "RMW_IMPLEMENTATION: $RMW_IMPLEMENTATION"

echo "2. Checking PyTorch & CUDA Hardware Acceleration:"
python3 -c "import torch; print('  CUDA Available:', torch.cuda.is_available()); print('  Device Name:', torch.cuda.get_device_name(0) if torch.cuda.is_available() else 'N/A')"

echo "3. Checking OpenCV & Ultralytics YOLO:"
python3 -c "import cv2, ultralytics; print('  OpenCV Version:', cv2.__version__); print('  Ultralytics Version:', ultralytics.__version__)"

echo "4. Checking Gazebo Classic & ROS 2 Bridge:"
which gzserver && which gzclient && echo "  Gazebo binaries present."

echo "=== All Core Environment Checks Complete ==="

