@echo off
:: 1. In das richtige Projektverzeichnis wechseln
cd /d "C:\Users\jmcub\Documents\PlatformIO\Projects\SimMotion5\python"

:: 2. Die virtuelle Python-Umgebung aktivieren
call "C:\Users\jmcub\Documents\PlatformIO\Projects\SimMotion5\.venv\Scripts\activate.bat"

:: 3. Beide Skripte parallel in eigenen Fenstern starten
start "MSFS to X-Plane UDP" python msfs2024_to_xplane_udp.py
start "Teensy Logger & Plotly" python teensy_udp_logger_joystick_plotly.py --imu-port COM13

echo Beide Sim-Motion Skripte wurden erfolgreich gestartet!
pause
