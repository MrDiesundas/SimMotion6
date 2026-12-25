@echo off
cd /d "C:\Users\jmcub\Documents\PlatformIO\Projects\SimMotion5\python"
call "C:\Users\jmcub\Documents\PlatformIO\Projects\SimMotion5\.venv\Scripts\activate.bat"
rem Session-long UDP logger (firmware V5.19): button press = start/stop toggle,
rem 10 min cap, audible beeps, Plotly dashboard opens automatically.
python teensy_udp_logger_joystick_plotly.py --imu-port COM13
pause