@echo off
setlocal
cd /d "%~dp0"

echo ============================================================
echo   Inverted Pendulum Control ^& Analysis UI
echo ============================================================
echo.

if not exist "main.py" (
    echo [ERROR] main.py was not found next to launch_app.bat.
    echo Please EXTRACT the entire ZIP archive to a folder first,
    echo then double-click launch_app.bat inside the extracted folder.
    echo ^(Do not run launch_app.bat directly inside WinRAR or ZIP preview.^)
    echo.
    pause
    exit /b 1
)

set "PY_CMD="
if exist ".venv\Scripts\python.exe" (
    set "PY_CMD=.venv\Scripts\python.exe"
    goto :check_deps
)

where python >nul 2>&1
if %errorlevel%==0 (
    set "PY_CMD=python"
    goto :check_deps
)

where py >nul 2>&1
if %errorlevel%==0 (
    set "PY_CMD=py -3"
    goto :check_deps
)

echo [ERROR] Python 3.10+ was not found on PATH.
echo Please install Python 3.10 or newer from https://www.python.org/downloads/
echo (Make sure "Add Python to PATH" is checked during installation.)
echo.
pause
exit /b 1

:check_deps
%PY_CMD% -c "import PyQt5, pyqtgraph, numpy, scipy, serial" >nul 2>&1
if %errorlevel%==0 goto :launch

echo [INFO] Installing required Python packages from requirements.txt...
%PY_CMD% -m pip install --upgrade pip >nul 2>&1
%PY_CMD% -m pip install -r requirements.txt
if %errorlevel% neq 0 (
    echo.
    echo [ERROR] Package installation failed. Check your internet connection or Python environment.
    pause
    exit /b 1
)

:launch
echo [INFO] Launching Inverted Pendulum UI...
%PY_CMD% main.py %*
if %errorlevel% neq 0 (
    echo.
    echo [ERROR] Application exited with code %errorlevel%.
    pause
    exit /b %errorlevel%
)
endlocal
