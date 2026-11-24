@echo off
TITLE AGV Keyboard Teleoperation
COLOR 0B

echo ==========================================================================
echo          AUTONOMOUS WAREHOUSE AGV - MANUAL TELEOPERATION CONSOLE
echo ==========================================================================
echo Use keys:
echo    i : Forward
echo    , : Backward
echo    j : Turn Left
echo    l : Turn Right
echo    k : Stop
echo ==========================================================================

docker exec -it agv_dev_container bash -c "source /opt/ros/humble/setup.bash; ros2 run teleop_twist_keyboard teleop_twist_keyboard"

pause
