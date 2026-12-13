@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo ============================================================
echo   RADAR ONIBUS 371 + AVIOES (ADS-B) + ARDUINO UNO
echo   Av. Dom Helder Camara - Del Castilho, RJ
echo ============================================================
echo.
python radar_371.py
echo.
pause
