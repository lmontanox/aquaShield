@echo off
setlocal enabledelayedexpansion

echo ===================================================
echo   Installing Arduino CLI Compiler (Free & Offline)
echo ===================================================
echo.

:: Step 1: Download the ZIP
echo [1/4] Downloading latest Arduino CLI for Windows...
powershell -Command "[Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12; Invoke-WebRequest -Uri 'https://downloads.arduino.cc/arduino-cli/arduino-cli_latest_Windows_64bit.zip' -OutFile 'arduino-cli.zip'"

if not exist arduino-cli.zip (
    echo.
    echo ERROR: Failed to download Arduino CLI. Please check your internet connection.
    pause
    exit /b
)

:: Step 2: Extract the ZIP
echo [2/4] Extracting files to 'compiler' folder...
if not exist compiler mkdir compiler
powershell -Command "Expand-Archive -Path 'arduino-cli.zip' -DestinationPath 'compiler' -Force"
del arduino-cli.zip

if not exist compiler\arduino-cli.exe (
    echo.
    echo ERROR: Extraction failed. arduino-cli.exe not found.
    pause
    exit /b
)

:: Step 3: Configure packages
echo [3/4] Initializing index and updating packages...
cd compiler
arduino-cli config init --overwrite
arduino-cli core update-index

:: Step 4: Install boards & libraries
echo [4/4] Installing Arduino Uno R4 core...
arduino-cli core install arduino:renesas_uno

echo.
echo Installing JAndrassy's ArduinoOTA library...
arduino-cli lib install "ArduinoOTA"

echo.
echo ===================================================
echo   SUCCESS: Compiler Setup Complete!
echo ===================================================
echo You can now use 'compile.bat' to build your code.
echo.
cd ..
pause
