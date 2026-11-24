#Requires -Version 5
<#
.SYNOPSIS
  Run ONLY Assignment #02 stack (Gazebo + robot + sensors + RSP + diff-drive odom).
  NO Nav2, NO YOLO, NO sim_realism, NO Mission Control.
.PARAMETER gui
  Pass -gui to open the Gazebo 3D client window (requires display).
.PARAMETER rviz
  Pass -rviz to open RViz2.
.NOTES
  Requires Docker Desktop to be running. Compose file: D:\AGV\docker\docker-compose.yml
#>
param(
    [switch]$gui,
    [switch]$rviz
)
Set-Location D:\AGV

# --- 1. Verify Docker daemon ---
$ping = docker info --format "{{.ServerVersion}}" 2>&1
if ($LASTEXITCODE -ne 0) {
    Write-Host "[ERROR] Docker daemon is not running. Start Docker Desktop first." -ForegroundColor Red
    exit 1
}
Write-Host "[OK] Docker daemon version: $ping" -ForegroundColor Green

# --- 2. Start container ---
Set-Location docker
docker compose up -d
Set-Location ..

# --- 3. Confirm container is Up ---
$status = docker ps --filter "name=agv_dev_container" --format "{{.Status}}"
if (-not $status) {
    Write-Host "[ERROR] agv_dev_container is not running." -ForegroundColor Red
    exit 1
}
Write-Host "[OK] Container status: $status" -ForegroundColor Green

# --- 4. Build launch args ---
$guiArg  = if ($gui)  { "true" } else { "false" }
$rvizArg = if ($rviz) { "true" } else { "false" }
$cmdPrefix = if ($gui -or $rviz) { "export XDG_RUNTIME_DIR=/tmp/runtime-agv ; mkdir -p /tmp/runtime-agv && chmod 700 /tmp/runtime-agv ; export DISPLAY=:0 ; export QT_QPA_PLATFORM=xcb ; " } else { "xvfb-run -a " }

Write-Host "[LAUNCH] assignment2.launch.py  gui:=$guiArg  rviz:=$rvizArg" -ForegroundColor Cyan

# --- 5. Launch inside container ---
docker exec -i agv_dev_container bash -c `
  "source /opt/ros/humble/setup.bash ; source /home/agv/agv_ws/install/setup.bash ; $cmdPrefix ros2 launch agv_bringup assignment2.launch.py gui:=$guiArg rviz:=$rvizArg"
