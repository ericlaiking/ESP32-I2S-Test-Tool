@echo off
setlocal enabledelayedexpansion
cd /d "%~dp0"

echo ========================================================
echo   ESP32 Full-Duplex I2S Tool v2.1.1 - EXE Builder
echo ========================================================

python --version >nul 2>&1
if %errorlevel% neq 0 (
    echo [ERROR] Cannot find Python!
    pause
    exit /b 1
)

if not exist .\venv\ (
    echo [INFO] Creating local virtual environment...
    python -m venv venv
)

echo [INFO] Installing dependencies (pyserial, pyinstaller)...
.\venv\Scripts\python.exe -m pip install pyserial pyinstaller --quiet
if %errorlevel% neq 0 (
    echo [ERROR] Failed to install dependencies!
    pause
    exit /b 1
)

echo [INFO] Building standalone EXE...
.\venv\Scripts\pyinstaller.exe --noconfirm --clean --onefile --windowed --icon "assets\app_icon.ico" --name "ESP32_I2S_Tool_v2.1.1" --hidden-import "serial.tools.list_ports" --add-data "assets;assets" esp32_i2s_tool.py
if %errorlevel% neq 0 (
    echo [ERROR] Build failed!
    pause
    exit /b 1
)

copy /Y config.json dist\config.json >nul

echo.
echo ========================================================
echo   [SUCCESS] Executable created:
echo   .\dist\ESP32_I2S_Tool_v2.1.1.exe
echo ========================================================
pause
