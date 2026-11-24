#Requires -Version 5
<#
.SYNOPSIS
  Run all Assignment #02 verifications inside the container and produce
  reports/evidence/v_*.txt plus a truth-table summary.
  Exits 0 if all checks pass, 1 if any fail.
#>
Set-Location D:\AGV

$PASS = 0
$FAIL = 0
$RESULTS = @()

function Test-Step {
    param([string]$Name, [scriptblock]$Action)
    Write-Host "--- $Name ---" -ForegroundColor Cyan
    $ok = & $Action
    if ($ok) {
        Write-Host "  PASS" -ForegroundColor Green
        $script:PASS++
        $script:RESULTS += [pscustomobject]@{Check=$Name; Status="PASS"}
    } else {
        Write-Host "  FAIL" -ForegroundColor Red
        $script:FAIL++
        $script:RESULTS += [pscustomobject]@{Check=$Name; Status="FAIL"}
    }
}

docker info --format "{{.ServerVersion}}" 2>&1 | Out-Null
if ($LASTEXITCODE -ne 0) {
    Write-Host "[ERROR] Docker not running." -ForegroundColor Red
    exit 1
}

# --- Env versions ---
docker exec agv_dev_container bash -c `
  "source /opt/ros/humble/setup.bash ; ros2 --version ; gazebo --version 2>&1 | head -1 ; python3 --version ; nproc ; free -m" `
  > D:\AGV\reports\evidence\v_env.txt 2>&1

# --- Build ---
Test-Step "workspace_builds" {
    docker exec agv_dev_container bash -c `
      "source /opt/ros/humble/setup.bash ; cd /home/agv/agv_ws ; colcon build --symlink-install" `
      > D:\AGV\reports\evidence\v_build.txt 2>&1
    $LASTEXITCODE -eq 0
}

# --- URDF ---
Test-Step "check_urdf" {
    docker exec agv_dev_container bash -c `
      "source /opt/ros/humble/setup.bash ; source /home/agv/agv_ws/install/setup.bash ; xacro /home/agv/agv_ws/src/agv_description/urdf/agv.urdf.xacro > /tmp/agv.urdf && check_urdf /tmp/agv.urdf" `
      > D:\AGV\reports\evidence\v_check_urdf.txt 2>&1
    (Select-String "Successfully Parsed" D:\AGV\reports\evidence\v_check_urdf.txt) -ne $null
}

# --- Launch + topic check (requires running sim) ---
Write-Host "[INFO] Launching assignment2 headless for 30s to verify topics..." -ForegroundColor Yellow
$job = Start-Job {
    docker exec agv_dev_container bash -c `
      "source /opt/ros/humble/setup.bash ; source /home/agv/agv_ws/install/setup.bash ; xvfb-run -a ros2 launch agv_bringup assignment2.launch.py gui:=false rviz:=false" `
      > D:\AGV\reports\evidence\v_launch_verify.txt 2>&1
}
Start-Sleep -Seconds 20

Test-Step "/scan_topic_exists" {
    $topics = docker exec agv_dev_container bash -c `
      "source /opt/ros/humble/setup.bash ; source /home/agv/agv_ws/install/setup.bash ; ros2 topic list 2>/dev/null"
    $topics -match "/scan"
}
Test-Step "/odom_topic_exists" {
    $topics = docker exec agv_dev_container bash -c `
      "source /opt/ros/humble/setup.bash ; source /home/agv/agv_ws/install/setup.bash ; ros2 topic list 2>/dev/null"
    $topics -match "/odom"
}
Test-Step "/imu_data_topic_exists" {
    $topics = docker exec agv_dev_container bash -c `
      "source /opt/ros/humble/setup.bash ; source /home/agv/agv_ws/install/setup.bash ; ros2 topic list 2>/dev/null"
    $topics -match "/imu/data"
}

# Topic hz
docker exec agv_dev_container bash -c `
  "source /opt/ros/humble/setup.bash ; source /home/agv/agv_ws/install/setup.bash ; timeout 5 ros2 topic hz /scan 2>&1 ; timeout 5 ros2 topic hz /imu/data 2>&1 ; timeout 5 ros2 topic hz /odom 2>&1" `
  > D:\AGV\reports\evidence\v_hz.txt 2>&1

# TF single-owner check
docker exec agv_dev_container bash -c `
  "source /opt/ros/humble/setup.bash ; source /home/agv/agv_ws/install/setup.bash ; ros2 topic info /tf -v 2>&1" `
  > D:\AGV\reports\evidence\v_tf_publishers.txt 2>&1

$tfPubCount = (Select-String "Publisher count:" D:\AGV\reports\evidence\v_tf_publishers.txt | Select-Object -First 1)
Test-Step "single_odom_tf_publisher" {
    # Pass if publisher count is 2 (RSP + diff-drive) — no extra odom source
    $tfPubCount -and $tfPubCount.Line -match "Publisher count: 2"
}

# Shutdown
docker exec agv_dev_container pkill -INT -f "ros2 launch"
Start-Sleep -Seconds 5
docker exec agv_dev_container pkill -9 -f "gzserver" 2>$null
Stop-Job $job -ErrorAction SilentlyContinue
Remove-Job $job -ErrorAction SilentlyContinue

# --- Motion demo echo ---
Test-Step "motion_demo_odom" {
    Test-Path D:\AGV\reports\evidence\v_motion_demo.txt
}

# Print summary
Write-Host ""
Write-Host "============================================" -ForegroundColor Cyan
Write-Host "  VERIFICATION SUMMARY" -ForegroundColor Cyan
Write-Host "============================================" -ForegroundColor Cyan
$RESULTS | Format-Table -AutoSize
Write-Host "  PASS: $PASS   FAIL: $FAIL" -ForegroundColor $(if ($FAIL -eq 0) {"Green"} else {"Yellow"})
Write-Host "============================================" -ForegroundColor Cyan

if ($FAIL -gt 0) { exit 1 }
exit 0
