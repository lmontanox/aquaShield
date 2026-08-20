@echo off
echo ===================================================
echo   Compiling Arduino Sketch (water_pressure)
echo ===================================================
echo.

if not exist compiler\arduino-cli.exe (
    echo ERROR: Arduino CLI not found in 'compiler' folder.
    echo Please run 'install_compiler.bat' first to set up the compiler.
    echo.
    pause
    exit /b
)

:: Compile the sketch
echo Compiling...
compiler\arduino-cli compile --fqbn arduino:renesas_uno:unor4wifi --output-dir build arduino/water_pressure

if %errorlevel% neq 0 (
    echo.
    echo ERROR: Compilation failed. Please check the logs above.
    pause
    exit /b
)

echo.
echo ===================================================
echo   SUCCESS: Compilation Completed!
echo ===================================================
echo Your compiled firmware is located at:
echo [build/water_pressure.ino.bin]
echo.
echo You can now load this file in your Web Dashboard
echo and upload/flash it to your Arduino wirelessly!
echo.
pause
