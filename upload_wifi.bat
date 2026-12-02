@echo off
setlocal enabledelayedexpansion

echo ===================================================
echo   Uploading Sketch via Wi-Fi (OTA)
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
compiler\arduino-cli compile --fqbn arduino:renesas_uno:unor4wifi --output-dir build arduino/water_pressure

if %errorlevel% neq 0 (
    echo.
    echo ERROR: Compilation failed. Please check the logs.
    pause
    exit /b
)

echo.
echo ===================================================
echo   Compilation Successful. Ready for Wi-Fi Upload
echo ===================================================
echo.

set "IP=192.168.4.1"
set /p "USER_IP=Enter Arduino IP address [Default: 192.168.4.1]: "

if not "!USER_IP!"=="" (
    set "IP=!USER_IP!"
)

echo.
echo Pushing firmware to http://!IP!/api/update ...
curl.exe --connect-timeout 10 --max-time 60 -H "Expect:" -X POST --data-binary "@build/water_pressure.ino.bin" "http://!IP!/api/update"

if %errorlevel% neq 0 (
    echo.
    echo ERROR: Upload failed. Please check your connection to the Arduino.
    pause
    exit /b
)

echo.
echo.
echo ===================================================
echo   SUCCESS: Firmware Uploaded over Wi-Fi!
echo ===================================================
echo The Arduino is rebooting...
echo.
pause
