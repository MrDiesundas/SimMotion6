@echo off
rem Start SolidCraft with live remote control on 127.0.0.1:7878
rem (needed by python\Pose-Slider-GUI.py, Sine-Slider-GUI.py and solidcraft_live.py).
rem Opens SimMotion_v6.sc from this folder.

start "" "C:\Program Files\SolidCraft\solidcraft.exe" --control 7878 "%~dp0SimMotion_cpl.sc"
