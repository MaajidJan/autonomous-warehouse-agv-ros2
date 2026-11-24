#Requires -Version 5
<#
.SYNOPSIS
  Cleanly stop all ROS 2 / Gazebo processes inside the container.
  Does NOT stop the container itself (so logs remain accessible).
#>
Write-Host "[STOP] Sending SIGINT to all ROS 2 / Gazebo processes inside agv_dev_container..." -ForegroundColor Yellow

docker exec agv_dev_container pkill -INT -f "ros2|gzserver|gzclient|rviz2|component_container|robot_state_publisher|ekf_node|yolo|cargo|mission_control|xvfb-run" 2>$null

Start-Sleep -Seconds 3

# Force-kill any remaining stragglers
docker exec agv_dev_container pkill -9 -f "ros2|gzserver|gzclient|rviz2|component_container|robot_state_publisher|ekf_node|yolo|cargo|mission_control|xvfb-run" 2>$null

$remaining = docker exec agv_dev_container pgrep -f "ros2|gzserver|gzclient|rviz2|component_container" 2>$null
if ($remaining) {
    Write-Host "[WARN] Still running: $remaining" -ForegroundColor Yellow
} else {
    Write-Host "[OK] All ROS 2 / Gazebo processes stopped." -ForegroundColor Green
}
