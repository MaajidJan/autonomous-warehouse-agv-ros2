#Requires -Version 5
<#
.SYNOPSIS
  Run ONLY Assignment #02 stack (Gazebo + robot + sensors + RSP + diff-drive odom).
  NO Nav2, NO YOLO, NO sim_realism, NO Mission Control.
.PARAMETER gui
  Pass -gui to open the Gazebo 3D client window (requires display).
.PARAMETER rviz
  Pass -rviz to open RViz2.
#>
param(
    [switch]$gui,
    [switch]$rviz
)
$env:Path = [Environment]::GetEnvironmentVariable("Path","Machine") + ";" + [Environment]::GetEnvironmentVariable("Path","User")
Set-Location D:\AGV

$ping = docker info --format "{{.ServerVersion}}" 2>&1
if ($LASTEXITCODE -ne 0) {
    Write-Host "[ERROR] Docker daemon is not running. Start Docker Desktop first." -ForegroundColor Red
    exit 1
}
Write-Host "[OK] Docker daemon version: $ping" -ForegroundColor Green

Set-Location docker
docker compose up -d
Set-Location ..

$status = docker ps --filter "name=agv_dev_container" --format "{{.Status}}"
if (-not $status) {
    Write-Host "[ERROR] agv_dev_container is not running." -ForegroundColor Red
    exit 1
}
Write-Host "[OK] Container status: $status" -ForegroundColor Green

$guiArg  = if ($gui)  { "true" } else { "false" }
$rvizArg = if ($rviz) { "true" } else { "false" }
$envSetup = "export XDG_RUNTIME_DIR=/tmp/runtime-agv ; mkdir -p /tmp/runtime-agv && chmod 700 /tmp/runtime-agv ; export DISPLAY=:0 ; export QT_QPA_PLATFORM=xcb ; export GAZEBO_RESOURCE_PATH=/usr/share/gazebo-11:/home/agv/agv_ws/src/agv_sim ; export GAZEBO_MODEL_DATABASE_URI='' ; "

Write-Host "[LAUNCH] assignment2.launch.py  gui:=$guiArg  rviz:=$rvizArg" -ForegroundColor Cyan

docker exec -i agv_dev_container bash -c `
  "source /opt/ros/humble/setup.bash ; source /home/agv/agv_ws/install/setup.bash ; $envSetup ros2 launch agv_bringup assignment2.launch.py gui:=$guiArg rviz:=$rvizArg"
