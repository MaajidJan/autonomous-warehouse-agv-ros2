#Requires -Version 5
<#
.SYNOPSIS
  Launch the AGV Mission Control GUI (camera viewer, telemetry, lift controls, navigation dispatch).
#>
Set-Location D:\AGV

Write-Host "[LAUNCH] Starting AGV Mission Control Station GUI..." -ForegroundColor Cyan

# Start agv_cargo_node in the background only if not already running
$cargoCheck = docker exec agv_dev_container pgrep -f agv_cargo_node 2>$null
if (-not $cargoCheck) {
    docker exec -d agv_dev_container bash -c `
      "source /opt/ros/humble/setup.bash ; source /home/agv/agv_ws/install/setup.bash ; ros2 run agv_docking agv_cargo_node"
}

# Launch the Qt Mission Control GUI window with clean XDG runtime
docker exec -i agv_dev_container bash -c `
  "source /opt/ros/humble/setup.bash ; source /home/agv/agv_ws/install/setup.bash ; export XDG_RUNTIME_DIR=/tmp/runtime-agv ; mkdir -p /tmp/runtime-agv && chmod 700 /tmp/runtime-agv ; export DISPLAY=:0 ; export QT_QPA_PLATFORM=xcb ; ros2 run agv_mission_control agv_mission_control_node"
