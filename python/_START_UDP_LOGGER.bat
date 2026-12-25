@echo off
cd /d "C:\Users\jmcub\Documents\PlatformIO\Projects\SimMotion5\python"
call "C:\Users\jmcub\Documents\PlatformIO\Projects\SimMotion5\.venv\Scripts\activate.bat"
rem V5.19 UDP log channel: capture over Ethernet, no USB cable required.
rem Optional WitMotion IMU overlay: keep --imu-port when the IMU is connected.
python teensy_serial_logger.py --udp --duration 600 --imu-port COM13
pause