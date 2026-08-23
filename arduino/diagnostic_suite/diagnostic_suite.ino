#include <Wire.h>
#include <WiFiS3.h>

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    ; // Wait for serial port to connect
  }
  delay(2000); // Give the serial monitor a moment to open
  
  Serial.println("\n========================================");
  Serial.println("  Arduino UNO R4 WiFi Diagnostic Suite  ");
  Serial.println("========================================");

  // 1. Analog Input (Water Pressure Sensor on A0)
  Serial.println("\n[1] Testing Analog Input (A0 - Water Pressure Sensor)");
  int a0_val = analogRead(A0);
  float voltage = a0_val * (5.0 / 1023.0);
  Serial.print("    A0 Raw Value: "); Serial.println(a0_val);
  Serial.print("    A0 Voltage:   "); Serial.print(voltage); Serial.println(" V");

  // 2. I2C Bus Scanner (Standard)
  Serial.println("\n[2] Scanning I2C Bus (Wire - Standard Pins SDA/SCL)");
  scanI2C(Wire);

  // 3. I2C Bus Scanner (Qwiic)
  Serial.println("\n[3] Scanning I2C Bus (Wire1 - Qwiic Connector)");
  #if defined(ARDUINO_UNOR4_WIFI) || defined(Wire1)
  scanI2C(Wire1);
  #else
  Serial.println("    Wire1 not defined on this board.");
  #endif

  // 4. Wi-Fi Module Test
  Serial.println("\n[4] Testing Wi-Fi Module (ESP32-S3 Co-processor)");
  testWiFi();

  Serial.println("\n========================================");
  Serial.println("         Diagnostics Complete           ");
  Serial.println("========================================");
}

void loop() {
  // One-shot diagnostic run; nothing needed in loop
  delay(1000);
}

void scanI2C(TwoWire &bus) {
  byte error, address;
  int nDevices = 0;
  bus.begin();
  for(address = 1; address < 127; address++ ) {
    bus.beginTransmission(address);
    error = bus.endTransmission();
    if (error == 0) {
      Serial.print("    [+] Found device at 0x");
      if (address < 16) Serial.print("0");
      Serial.println(address, HEX);
      nDevices++;
    } else if (error == 4) {
      Serial.print("    [!] Unknown error at 0x");
      if (address < 16) Serial.print("0");
      Serial.println(address, HEX);
    }
  }
  if (nDevices == 0) {
    Serial.println("    [-] No I2C devices found on this bus.");
  } else {
    Serial.println("    I2C scan complete.");
  }
}

void testWiFi() {
  if (WiFi.status() == WL_NO_MODULE) {
    Serial.println("    [!] Communication with WiFi module failed!");
    return;
  }

  String fv = WiFi.firmwareVersion();
  Serial.print("    [+] Firmware Version: ");
  Serial.println(fv);

  byte mac[6];
  WiFi.macAddress(mac);
  Serial.print("    [+] MAC Address: ");
  for (int i = 5; i >= 0; i--) {
    if (mac[i] < 16) { Serial.print("0"); }
    Serial.print(mac[i], HEX);
    if (i > 0) { Serial.print(":"); }
  }
  Serial.println();

  Serial.println("    [*] Scanning for Wi-Fi networks (this takes a few seconds)...");
  int numSsid = WiFi.scanNetworks();
  if (numSsid == -1) {
    Serial.println("    [-] Couldn't scan for networks.");
  } else {
    Serial.print("    [+] Found ");
    Serial.print(numSsid);
    Serial.println(" network(s). Top 3 signals:");
    
    int displayCount = (numSsid > 3) ? 3 : numSsid;
    for (int i = 0; i < displayCount; i++) {
      Serial.print("        ");
      Serial.print(i + 1);
      Serial.print(": ");
      Serial.print(WiFi.SSID(i));
      Serial.print(" (");
      Serial.print(WiFi.RSSI(i));
      Serial.println(" dBm)");
    }
    if (numSsid > 3) {
      Serial.println("        ...");
    }
  }
}
