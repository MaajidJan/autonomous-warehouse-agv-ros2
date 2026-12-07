#Requires -Version 5
<#
.SYNOPSIS
  Launch the CEP Evaluation & Plotting Suite (Tasks 1, 2, 4, 5) alongside the running simulation.
#>
$env:Path = [Environment]::GetEnvironmentVariable("Path","Machine") + ";" + [Environment]::GetEnvironmentVariable("Path","User")
Set-Location D:\AGV

$envSetup = "export XDG_RUNTIME_DIR=/tmp/runtime-agv ; mkdir -p /tmp/runtime-agv && chmod 700 /tmp/runtime-agv ; export DISPLAY=:0 ; export QT_QPA_PLATFORM=xcb ; "
Write-Host "[LAUNCH] CEP Evaluation & Plotting Suite..." -ForegroundColor Cyan
docker exec -i agv_dev_container bash -c `
  "source /opt/ros/humble/setup.bash ; source /home/agv/agv_ws/install/setup.bash ; $envSetup python3 /home/agv/AGV/scripts/cep_evaluator.py"
