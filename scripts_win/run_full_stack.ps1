#Requires -Version 5
<#
.SYNOPSIS
  Run the FULL AGV stack (Nav2, perception, cargo, Mission Control).
.PARAMETER headless
  -headless: no GUI, no Mission Control window (for automated tests/CI).
.PARAMETER noApp
  -noApp: skip Mission Control C++ app.
.PARAMETER noYolo
  -noYolo: skip YOLO perception node.
.PARAMETER rviz
  -rviz: open RViz2 navigation display.
#>
param(
    [switch]$headless,
    [switch]$noApp,
    [switch]$noYolo,
    [switch]$rviz
)
$env:Path = [Environment]::GetEnvironmentVariable("Path","Machine") + ";" + [Environment]::GetEnvironmentVariable("Path","User")
Set-Location D:\AGV

# --- Verify Docker ---
docker info --format "{{.ServerVersion}}" 2>&1 | Out-Null
if ($LASTEXITCODE -ne 0) {
    Write-Host "[ERROR] Docker daemon is not running. Start Docker Desktop first." -ForegroundColor Red
    exit 1
}

Set-Location docker
docker compose up -d
Set-Location ..

$status = docker ps --filter "name=agv_dev_container" --format "{{.Status}}"
if (-not $status) {
    Write-Host "[ERROR] agv_dev_container is not running." -ForegroundColor Red
    exit 1
}
Write-Host "[OK] Container: $status" -ForegroundColor Green

$guiArg        = if ($headless) { "false" } else { "true" }
$nativeArg     = if ($headless -or $noApp) { "false" } else { "true" }
$perceptionArg = if ($noYolo) { "false" } else { "true" }
$rvizArg       = if ($rviz -and -not $headless) { "true" } else { "false" }
$envSetup      = "export XDG_RUNTIME_DIR=/tmp/runtime-agv ; mkdir -p /tmp/runtime-agv && chmod 700 /tmp/runtime-agv ; export DISPLAY=:0 ; export QT_QPA_PLATFORM=xcb ; export GAZEBO_MASTER_URI=http://localhost:11346 ; export IGN_PARTITION=agv_warehouse ; export ROS_DOMAIN_ID=77 ; export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA ; export GAZEBO_RESOURCE_PATH=/usr/share/gazebo-11:/home/agv/agv_ws/src/agv_sim ; export GAZEBO_MODEL_DATABASE_URI='' ; "

Write-Host "[BUILD] Ensuring workspace packages are up to date..." -ForegroundColor Cyan
docker exec agv_dev_container bash -c "source /opt/ros/humble/setup.bash ; cd /home/agv/agv_ws ; colcon build --symlink-install --packages-select agv_description agv_sim agv_docking agv_perception agv_mission_control agv_bringup" | Out-Null

Write-Host "[LAUNCH] full_stack.launch.py  gui:=$guiArg  native_app:=$nativeArg  perception:=$perceptionArg  rviz:=$rvizArg" -ForegroundColor Cyan

docker exec -i agv_dev_container bash -c `
  "source /opt/ros/humble/setup.bash ; source /home/agv/agv_ws/install/setup.bash ; $envSetup ros2 launch agv_bringup full_stack.launch.py gui:=$guiArg native_app:=$nativeArg rviz:=$rvizArg perception:=$perceptionArg"
