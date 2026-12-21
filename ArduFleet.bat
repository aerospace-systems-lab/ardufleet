@echo off
rem Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
rem Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
rem ArduFleet: double-click to pick a mission and fly it.
rem Where the MAVLink router is. 14555 is the ardupilot-multi-sim simulator (14554 is left for Mission Planner); a real router setup may differ.
set CONN=tcp:127.0.0.1:14555

cd /d "%~dp0"
title ArduFleet
".venv\Scripts\python.exe" -c "import pymavlink" 2>nul
if errorlevel 1 (
  echo First run: making a Python environment in .venv and installing pymavlink. This needs the internet.
  py -3 -m venv .venv 2>nul || python -m venv .venv
  ".venv\Scripts\python.exe" -m pip install --disable-pip-version-check -r requirements.txt
  if errorlevel 1 (
    echo.
    echo Could not install pymavlink. Check the internet connection, then try again.
    pause
    exit /b 1
  )
)
set ARDUFLEET_CONN=%CONN%
".venv\Scripts\python.exe" -m ardufleet %*
pause
