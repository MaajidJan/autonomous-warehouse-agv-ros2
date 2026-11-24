#Requires -Version 5
<#
.SYNOPSIS
  Launch the AGV Mission Control GUI (camera viewer, telemetry, lift controls, navigation dispatch).
#>
Set-Location D:\AGV

Write-Host "[LAUNCH] Starting AGV Mission Control Station GUI..." -ForegroundColor Cyan

docker exec -i agv_dev_container bash -c `
  "source /opt/ros/humble/setup.bash ; source /home/agv/agv_ws/install/setup.bash ; ros2 run agv_mission_control agv_mission_control_node"
