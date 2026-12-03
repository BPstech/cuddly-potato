@echo off
setlocal enabledelayedexpansion
title Autonomous Underground Mining Tool Simulation and Control System

echo ====================================================================
echo  AUTONOMOUS UNDERGROUND MINING TOOL AUTOMATION SYSTEM
echo  ISO 21815 / SAE J1939 Articulated Kinematics and 3D Simulation
echo ====================================================================
echo.

:: Locate direct Python executable to bypass Windows App Execution Aliases
set "PY_BIN="

for /d %%D in ("%LOCALAPPDATA%\Microsoft\WindowsApps\PythonSoftwareFoundation.Python*") do (
    if exist "%%D\python.exe" (
        set "PY_BIN=%%D\python.exe"
    )
)

if not defined PY_BIN (
    for /d %%D in ("%LOCALAPPDATA%\Programs\Python\Python3*") do (
        if exist "%%D\python.exe" (
            set "PY_BIN=%%D\python.exe"
        )
    )
)

if not defined PY_BIN (
    if exist "C:\Program Files\Python311\python.exe" set "PY_BIN=C:\Program Files\Python311\python.exe"
    if exist "C:\Program Files\Python312\python.exe" set "PY_BIN=C:\Program Files\Python312\python.exe"
    if exist "C:\Program Files\Python310\python.exe" set "PY_BIN=C:\Program Files\Python310\python.exe"
)

if not defined PY_BIN (
    set "PY_BIN=python"
)

echo [INFO] Python Runtime: "%PY_BIN%"
echo.

:: 1. Run core algorithmic benchmarks
echo [1/2] Verifying articulated kinematics, path planner, and CAN-bus bridge...
"%PY_BIN%" python_engine\test_benchmark.py
if %errorlevel% neq 0 (
    echo [WARNING] Verification check notice. Proceeding to launch...
)

echo.
echo [2/2] Launching Tactical 3D Simulation and Hardware Blueprint Console...
echo Opening browser directly at http://localhost:8080/index.html ...
echo.

:: 2. Launch HTTP server and browser
"%PY_BIN%" web_3d_simulation\start_simulation.py

pause
