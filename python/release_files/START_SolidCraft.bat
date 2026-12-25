@echo off
rem Opens the SimMotion assembly in SolidCraft with remote control on 127.0.0.1:7878,
rem so that SimMotion-Pose-Sliders.exe can move it.
set "SC=%ProgramFiles%\SolidCraft\solidcraft.exe"
if not exist "%SC%" set "SC=%LOCALAPPDATA%\Programs\SolidCraft\solidcraft.exe"
if not exist "%SC%" (
    echo SolidCraft was not found. Install it first, then run this file again.
    pause
    exit /b 1
)
start "" "%SC%" --control 7878 "%~dp0cad\SimMotion_cpl.sc"
