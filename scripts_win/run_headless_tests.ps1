#Requires -Version 5
<#
.SYNOPSIS
  Run assignment2 in headless mode (no Gazebo GUI, no RViz, no Mission Control).
  Suitable for automated CI testing and performance profiling.
#>
Set-Location D:\AGV

docker info --format "{{.ServerVersion}}" 2>&1 | Out-Null
if ($LASTEXITCODE -ne 0) {
    Write-Host "[ERROR] Docker daemon not running." -ForegroundColor Red
    exit 1
}

Set-Location docker
docker compose up -d
Set-Location ..

docker exec -it agv_dev_container bash -c `
  "source /opt/ros/humble/setup.bash ; source /home/agv/agv_ws/install/setup.bash ; xvfb-run -a ros2 launch agv_bringup assignment2.launch.py gui:=false rviz:=false"
