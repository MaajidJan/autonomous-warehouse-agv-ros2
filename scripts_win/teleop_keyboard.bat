@echo off
TITLE AGV Keyboard Teleoperation
COLOR 0B

echo ==========================================================================
echo          AUTONOMOUS WAREHOUSE AGV - MANUAL TELEOPERATION CONSOLE
echo ==========================================================================
echo Connecting to ROS 2 /cmd_vel via Docker container...

wsl -d Ubuntu-24.04 bash -c "cd /mnt/d/AGV && chmod +x teleop_keyboard.sh && ./teleop_keyboard.sh"

pause

