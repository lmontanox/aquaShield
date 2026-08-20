@echo off
setlocal enabledelayedexpansion

echo ===================================================
echo   Uploading Sketch via USB (First-Time Setup)
echo ===================================================
echo.

if not exist compiler\arduino-cli.exe (
    echo ERROR: Arduino CLI not found in 'compiler' folder.
    echo Please run 'install_compiler.bat' first.
    echo.
    pause
    exit /b
)

:: Compile first to make sure we have the latest binary
echo Compiling sketch...
compiler\arduino-cli compile --fqbn arduino:renesas_uno:unor4wifi arduino/water_pressure

if %errorlevel% neq 0 (
    echo.
    echo ERROR: Compilation failed. Please check the logs.
    pause
    exit /b
)

echo.
echo Searching for connected Arduino Uno R4 WiFi...
compiler\arduino-cli board list
echo.
set /p "PORT=Enter your Arduino COM port [Press ENTER to auto-detect COM3]: "
if "!PORT!"=="" set "PORT=COM3"

echo.
echo Uploading to !PORT!...
compiler\arduino-cli upload -p !PORT! --fqbn arduino:renesas_uno:unor4wifi arduino/water_pressure

if %errorlevel% neq 0 (
    echo.
    echo ERROR: Upload failed. Please check the USB connection.
    pause
    exit /b
)

echo.
echo ===================================================
echo   SUCCESS: Base Sketch Uploaded over USB!
echo ===================================================
echo Your Arduino is now running the telemetry sketch.
echo.
echo 1. Keep the Arduino plugged into USB.
echo 2. Double-click 'start.bat' to launch the Dashboard.
echo 3. Enter your Wi-Fi credentials in the Dashboard.
echo 4. Once connected, you can unplug the USB and flash
echo    wirelessy in the future!
echo.
pause
