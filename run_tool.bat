@echo off
setlocal enabledelayedexpansion
cd /d "%~dp0"

echo ========================================================
echo   ESP32 Multi-Format I2S Generator Tool - Launcher
echo ========================================================

:: 1. Check if Python is installed
python --version >nul 2>&1
if %errorlevel% neq 0 (
    echo [ERROR] Cannot find Python! Please install Python from https://www.python.org/
    echo Make sure to check "Add Python to PATH" during installation.
    pause
    exit /b 1
)

:: 2. Check if a venv exists and is functional
if exist .\venv\ (
    .\venv\Scripts\python.exe --version >nul 2>&1
    if %errorlevel% neq 0 (
        echo [INFO] Local venv is broken or from another PC, recreating...
        rd /s /q .\venv
    )
)

:: 3. Create venv if missing
if not exist .\venv\ (
    echo [INFO] Creating local virtual environment...
    python -m venv venv
    if %errorlevel% neq 0 (
        echo [ERROR] Failed to create virtual environment!
        pause
        exit /b 1
    )
)

:: 4. Install dependencies
echo [INFO] Checking dependencies (pyserial)...
.\venv\Scripts\python.exe -m pip install pyserial --quiet
if %errorlevel% neq 0 (
    echo [ERROR] Failed to install dependencies!
    pause
    exit /b 1
)

:: 5. Run the GUI tool
echo [INFO] Starting ESP32 I2S Tool GUI...
echo.
.\venv\Scripts\python.exe esp32_i2s_tool.py

if %errorlevel% neq 0 (
    echo.
    echo =========================================
    echo [CRASH] Python script exited with error.
    echo =========================================
    pause
)
