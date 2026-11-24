#Requires -Version 5
<#
.SYNOPSIS
  Cleanly stop all ROS 2 / Gazebo processes inside the container.
  Does NOT stop the container itself (so logs remain accessible).
#>
Write-Host "[STOP] Sending SIGINT to all ROS 2 / Gazebo processes inside agv_dev_container..." -ForegroundColor Yellow

docker exec agv_dev_container pkill -INT -f "ros2"
docker exec agv_dev_container pkill -INT -f "gzserver"
docker exec agv_dev_container pkill -INT -f "xvfb-run"

Start-Sleep -Seconds 5

# Force-kill stragglers
docker exec agv_dev_container pkill -9 -f "gzserver" 2>$null
docker exec agv_dev_container pkill -9 -f "ros2 daemon" 2>$null

$remaining = docker exec agv_dev_container pgrep -f "ros2|gzserver" 2>$null
if ($remaining) {
    Write-Host "[WARN] Still running: $remaining" -ForegroundColor Yellow
} else {
    Write-Host "[OK] All ROS 2 / Gazebo processes stopped." -ForegroundColor Green
}
