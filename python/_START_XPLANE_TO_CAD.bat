@echo off
rem X-Plane telemetry (UDP 49001) -> SimMotion_v6 CAD live, and saved to recordings\
if not exist recordings mkdir recordings
for /f %%i in ('powershell -NoProfile -Command "Get-Date -Format yyyy-MM-dd_HHmmss"') do set STAMP=%%i
python XPlane-Telemetry-CAD.py live --record recordings\flight_%STAMP%.csv
pause
