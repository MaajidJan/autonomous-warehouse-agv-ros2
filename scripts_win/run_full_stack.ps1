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
#>
param(
    [switch]$headless,
    [switch]$noApp,
    [switch]$noYolo
)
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
$cmdPrefix     = if ($headless) { "xvfb-run -a " } else { "" }

Write-Host "[LAUNCH] full_stack.launch.py  gui:=$guiArg  native_app:=$nativeArg  perception:=$perceptionArg" -ForegroundColor Cyan

docker exec -i agv_dev_container bash -c `
  "source /opt/ros/humble/setup.bash ; source /home/agv/agv_ws/install/setup.bash ; $cmdPrefix ros2 launch agv_bringup full_stack.launch.py gui:=$guiArg native_app:=$nativeArg rviz:=false perception:=$perceptionArg"
