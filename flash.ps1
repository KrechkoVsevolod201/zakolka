# Сборка и прошивка проекта ESP32 (запускать: powershell -File .\flash.ps1 [COM-порт])
param([string]$Port = "COM4")

& C:\Espressif\esp-idf-v5.5\export.ps1
if ($LASTEXITCODE) { throw "export.ps1 failed" }

idf.py -DIDF_TARGET=esp32 build
if ($LASTEXITCODE) { throw "build failed" }

idf.py -p $Port flash
if ($LASTEXITCODE) { throw "flash failed" }

Write-Host "Прошивка завершена. Монитор: idf.py -p $Port monitor" -ForegroundColor Green
