$evidenceDir = "D:\AGV\reports\evidence"
if (!(Test-Path $evidenceDir)) { New-Item -ItemType Directory -Path $evidenceDir -Force }

docker exec agv_dev_container bash -c 'pkill -9 -f gzserver; pkill -9 -f gzclient; pkill -9 -f ros2; sleep 3'
docker exec -d agv_dev_container bash -c 'source /opt/ros/humble/setup.bash ; source /home/agv/agv_ws/install/setup.bash ; xvfb-run -a ros2 launch agv_bringup full_stack.launch.py gui:=false native_app:=false rviz:=false > /tmp/baseline_stack.log 2>&1'
Start-Sleep -Seconds 15

$lines = @()
$lines += "=== GIT LOG ==="
$lines += (git log -1)
$lines += ""
$lines += "=== NPROC ==="
$lines += (docker exec agv_dev_container nproc)
$lines += ""
$lines += "=== MEMORY (free -m) ==="
$lines += (docker exec agv_dev_container free -m)
$lines += ""
$lines += "=== GZ STATS (timeout 5s) ==="
$lines += (docker exec agv_dev_container bash -c 'source /usr/share/gazebo/setup.sh; timeout 5 gz stats -p 2>&1')
$lines += ""
$lines += "=== TOP PROCESSES (top -b -n1) ==="
$lines += (docker exec agv_dev_container top -b -n1 | Select-Object -First 35)

$lines | Out-File -FilePath "$evidenceDir\n0_baseline.txt" -Encoding utf8
Write-Host "Baseline recorded successfully to $evidenceDir\n0_baseline.txt"
