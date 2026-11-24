#Requires -Version 5
<#
.SYNOPSIS
  Cleanly stop all ROS 2 / Gazebo processes inside agv_dev_container.
  Restarts the container process namespace so zero zombie ROS 2 / Gazebo nodes ever remain.
#>
Write-Host "[STOP] Stopping all ROS 2 / Gazebo processes inside agv_dev_container..." -ForegroundColor Yellow

docker restart agv_dev_container | Out-Null

$remaining = docker exec agv_dev_container pgrep -f "([g]zserver|[g]zclient|[r]viz2|[c]omponent_container|[e]kf_node|[a]gv_cargo|[a]ruco_dock)" 2>$null
if ($remaining) {
    Write-Host "[WARN] Still running: $remaining" -ForegroundColor Yellow
} else {
    Write-Host "[OK] All ROS 2 / Gazebo processes stopped cleanly (0 processes remaining)." -ForegroundColor Green
}
