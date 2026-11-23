@echo off
TITLE Autonomous Warehouse AGV MVP - Master System
COLOR 0A

echo ==========================================================================
echo       AUTONOMOUS WAREHOUSE AGV MVP - MASTER SYSTEM LAUNCHER
echo ==========================================================================
echo Subsystems Ready:
echo   - Gazebo 1000Hz Physics Engine (Headless ODE - Zero Crash)
echo   - Extended Kalman Filter State Estimation (50 Hz)
echo   - Nav2 (Smac 2D Planner + MPPI Trajectory Controller + Costmaps)
echo   - AMCL Localization and Warehouse Occupancy Grid Map
echo   - YOLOv8 Perception and LiDAR Azimuth Dynamic Safety Fusion
echo   - ArUco Precision Visual Servoing Docking Server
echo   - RViz2 3D Robot and Costmap Visualizer
echo   - Unified High-Performance Native C++ Industrial Mission Control Station
echo ==========================================================================
echo.
echo Select Bringup Mode:
echo   [1] Interactive 3D Simulation (Gazebo 3D World + Native C++ Mission Control) [Default]
echo   [2] Fast Headless Mode (Headless ODE Physics + Native C++ Mission Control)
echo   [3] Complete Studio (Gazebo 3D World + 3D RViz Sensor Console + Native C++ Station)
echo.
choice /C 123 /N /T 4 /D 1 /M "Enter choice [1, 2, or 3] (Auto-selects Gazebo 3D + Mission Control in 4s): "
if errorlevel 3 goto FULL_MODE
if errorlevel 2 goto FAST_MODE
goto SIM_MODE

:FAST_MODE
echo Launching Fast High-Performance Mode (Headless Physics + Native C++ Mission Control Station)...
wsl -d Ubuntu-24.04 bash -c "cd /mnt/d/AGV && chmod +x start_all.sh && ./start_all.sh headless"
goto END

:SIM_MODE
echo Launching Interactive Simulation (Gazebo 3D Simulation + Native C++ Mission Control Station)...
wsl -d Ubuntu-24.04 bash -c "cd /mnt/d/AGV && chmod +x start_all.sh && ./start_all.sh gazebo"
goto END

:FULL_MODE
echo Launching Complete Studio (Gazebo 3D + 3D RViz + Native C++ Mission Control)...
wsl -d Ubuntu-24.04 bash -c "cd /mnt/d/AGV && chmod +x start_all.sh && ./start_all.sh full"
goto END

:END
pause
