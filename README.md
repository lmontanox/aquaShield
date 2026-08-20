# AquaShield R4 - Arduino Water Pressure System

A modern, high-performance monitoring and configuration dashboard designed for the **Arduino Uno R4 WiFi** water pressure telemetry system. It provides dual-mode communication over **USB Serial (local bridge)** and **Wi-Fi Direct (network polling)**.

## System Architecture

```mermaid
graph TD
    A[Arduino Uno R4 WiFi] <-->|USB Serial 115200| B[Node.js Backend Server]
    B <-->|WebSockets / HTTP| C[Vite Dashboard Client]
    A <-->|Direct Wi-Fi HTTP API| C
```

---

## Folder Structure

- [arduino/water_pressure/](file:///C:/devWorkspace/arduino/water-pressure-workspace/arduino/water_pressure/) — Contains the C++ Arduino sketch for the Uno R4 WiFi.
- [server/](file:///C:/devWorkspace/arduino/water-pressure-workspace/server/) — Node.js Express & WebSocket server that bridges USB Serial telemetry to web clients.
- [client/](file:///C:/devWorkspace/arduino/water-pressure-workspace/client/) — A Vite-based web client with a premium dark-themed glassmorphism interface, a real-time canvas chart, and OTA upload progress tracking.

---

## 🛠️ Step-by-Step Setup Guide

### 1. Arduino Sketch Installation
1. Connect your **Arduino Uno R4 WiFi** to your PC using a USB-C cable.
2. Open the [water_pressure.ino](file:///C:/devWorkspace/arduino/water-pressure-workspace/arduino/water_pressure/water_pressure.ino) sketch in the Arduino IDE.
3. Install the **ArduinoOTA** library (by Juraj Andrassy) in the Arduino IDE:
   - Go to **Sketch > Include Library > Manage Libraries...**
   - Search for **"ArduinoOTA"** and click **Install**.
4. Select board **"Arduino Uno R4 WiFi"** and choose its COM port.
5. Upload the sketch via USB.
6. *Optional:* Wire your pressure transducer sensor to the Arduino:
   - **VCC** (5V) -> Arduino 5V
   - **GND** -> Arduino GND
   - **Signal** -> Arduino Analog Pin `A0`

---

### 2. Launch the Backend Server
The server handles the USB connection, auto-scans for Arduino hardware, and establishes a WebSocket server for live updates.

1. Dependencies are already installed! Just run:
   ```bash
   cd server
   npm start
   ```
2. The server will scan available COM ports and automatically connect to any detected Arduino Uno R4 WiFi (using its VID/PID).

---

### 3. Launch the Web Dashboard
1. Dependencies for the dashboard are already installed! Run:
   ```bash
   cd client
   npm run dev
   ```
2. Open the URL displayed in your terminal (typically `http://localhost:5173`).

---

## 🕹️ Using the System

### USB Serial Bridge Mode (Default)
In this mode, the dashboard talks to the local Node.js server.
- **Auto-Connect**: The Node.js server automatically locks onto your Arduino's serial port.
- **Wi-Fi Provisioning**: Enter your home network SSID and Password in the *Wi-Fi Credentials* panel and hit **Apply Wi-Fi Settings**. The settings are saved in the Arduino's EEPROM.
- **Reboot & Clear**: You can reboot the microcontroller remotely or clear the EEPROM credentials at any time.

### Wi-Fi Direct Mode
If you unplug the Arduino from your PC and power it via a wall outlet in another room:
1. Switch the mode toggle in the header to **Wi-Fi Direct**.
2. Input the Arduino's IP address (visible on the dashboard during USB mode connection) and click **Connect IP**.
3. The browser will poll the Arduino directly over HTTP, letting you view telemetry and update settings with zero server requirement!

---

## 📡 Wireless OTA Firmware Upload (Direct & Free!)

You can compile and deploy new sketches to the Arduino **wirelessy over Wi-Fi** using the dashboard, without needing the Arduino IDE open or any cloud subscription.

### How to Flash:
1. In the Arduino IDE, write your updated sketch.
2. Ensure your sketch contains the same OTA HTTP update server handling logic (copy the `POST /api/update` handler from our [water_pressure.ino](file:///C:/devWorkspace/arduino/water-pressure-workspace/arduino/water_pressure/water_pressure.ino) file).
3. Export the compiled binary file:
   - Select **Sketch > Export Compiled Binary** in the Arduino IDE menu.
   - This generates a `.bin` file in your sketch's build folder.
4. On the Web Dashboard (which must see the Arduino connected via Wi-Fi with a valid IP address):
   - Under **System Controls**, the **OTA Wireless Firmware Upload** panel will become active.
   - Click **Select Firmware (.bin)** and pick the exported `.bin` file.
   - Click **Upload & Flash Wireless**.
5. The dashboard will show a live progress bar. Once completed, the Arduino will apply the update, reboot, and boot into your new program!

---

## 💻 Arduino Serial Command Protocols (115200 Baud)

If you connect directly using a raw serial terminal (like the Arduino Serial Monitor), you can send the following plain-text commands (terminated by `\n`):

- `STATUS` - Prints current sensor values and connection parameters in JSON format.
- `WIFI:SSID:PASSWORD` - Configures new Wi-Fi credentials and saves them to EEPROM.
- `CLEAR` - Erases saved Wi-Fi configuration from EEPROM and disconnects.
- `RESET` - Restarts the microcontroller using a soft system reset.
