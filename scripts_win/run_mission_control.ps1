#Requires -Version 5
<#
.SYNOPSIS
  Launch the AGV Mission Control GUI (camera viewer, telemetry, lift controls, navigation dispatch).
#>
Set-Location D:\AGV

Write-Host "[LAUNCH] Starting AGV Mission Control Station GUI..." -ForegroundColor Cyan

# Also start agv_cargo_node in the background if not already running so lift controls work
docker exec agv_dev_container pkill -f agv_cargo_node 2>$null
docker exec -d agv_dev_container bash -c `
  "source /opt/ros/humble/setup.bash ; source /home/agv/agv_ws/install/setup.bash ; ros2 run agv_docking agv_cargo_node"

# Launch the Qt Mission Control GUI window
docker exec -i agv_dev_container bash -c `
  "source /opt/ros/humble/setup.bash ; source /home/agv/agv_ws/install/setup.bash ; export DISPLAY=:0 ; export QT_QPA_PLATFORM=xcb ; ros2 run agv_mission_control agv_mission_control_node"
