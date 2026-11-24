docker restart agv_dev_container
Start-Sleep -Seconds 3

docker exec -d agv_dev_container bash -c 'source /opt/ros/humble/setup.bash ; source /home/agv/agv_ws/install/setup.bash ; xvfb-run -a ros2 launch agv_bringup full_stack.launch.py gui:=false native_app:=false rviz:=false > /tmp/s1_stack.log 2>&1'
Start-Sleep -Seconds 15

$nodeList = docker exec agv_dev_container bash -c 'source /opt/ros/humble/setup.bash ; timeout 10 ros2 node list'
$nodeList | Out-File -FilePath D:\AGV\reports\evidence\s1_node_list.txt -Encoding utf8
Write-Host "=== CURRENT ACTIVE ROS 2 NODES ==="
$nodeList

$forbidden = @("sim_realism_node", "yolo_lidar_fusion_node", "yolo_perception_node")
$foundForbidden = $false
foreach ($f in $forbidden) {
    if ($nodeList -match $f) {
        Write-Host "[FAIL] Forbidden node running: $f" -ForegroundColor Red
        $foundForbidden = $true
    }
}
if (-not $foundForbidden) {
    Write-Host "[PASS] S1 complete: All noise and unneeded nodes removed from main stack." -ForegroundColor Green
}
