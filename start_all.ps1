Write-Host "==========================================================================" -ForegroundColor Cyan
Write-Host "      AUTONOMOUS WAREHOUSE AGV MVP - ONE-CLICK SYSTEM LAUNCHER           " -ForegroundColor Green
Write-Host "==========================================================================" -ForegroundColor Cyan
Write-Host "Launching full integrated stack in WSL2 container..." -ForegroundColor Yellow

wsl -d Ubuntu-24.04 bash -c "cd /mnt/d/AGV && chmod +x start_all.sh && ./start_all.sh"

