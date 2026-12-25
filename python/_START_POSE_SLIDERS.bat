@echo off
rem Heave / roll / pitch sliders for the SimMotion assembly in SolidCraft.
rem Needs SolidCraft started with --control 7878 (cad\_Solidcraft_remote.bat) and the
rem assembly (SimMotion_cpl) as the active design. Creates python\.venv on first run.
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
    echo Creating .venv ...
    python -m venv .venv || goto :error
    ".venv\Scripts\python.exe" -m pip install --quiet -r requirements-cad.txt || goto :error
)
".venv\Scripts\python.exe" Pose-Slider-GUI.py %*
goto :eof
:error
echo Setting up the Python environment failed.
pause
