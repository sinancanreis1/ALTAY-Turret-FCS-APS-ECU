$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $Root

if (-not (Test-Path ".\build\altay_hil_runner.exe")) {
    Write-Host "[BUILD] Compiling ALTAY Turret Mission ECU (C11 Firmware + C++20 6-DOF HIL)..." -ForegroundColor Cyan
    cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
    cmake --build build
}

Write-Host "[LAUNCH] Starting ALTAY VOLKAN-II FCS + AKKOR APS Tactical HIL Console..." -ForegroundColor Green
python .\apps\turret_hmi\hmi_app.py
