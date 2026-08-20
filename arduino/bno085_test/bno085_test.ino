#include <Wire.h>
#include <Adafruit_BNO08x.h>

// Initialize BNO08x object
Adafruit_BNO08x bno08x;
sh2_SensorValue_t sensorValue;

void scanBus(TwoWire &wireBus, const char* busName) {
  Serial.print(\n--- Scanning );
  Serial.print(busName);
  Serial.println( ---);
  byte count = 0;

  for (byte i = 1; i < 127; i++) {
    wireBus.beginTransmission(i);
    byte error = wireBus.endTransmission();
    if (error == 0) {
      Serial.print( [+] Found device at 0x);
      if (i < 16) Serial.print(0);
      Serial.print(i, HEX);
      if (i == 0x4A || i == 0x4B) {
        Serial.print( <-- Likely BNO08x IMU!);
      }
      Serial.println();
      count++;
    }
  }
  if (count == 0) {
    Serial.println( [-] No devices found on this bus.);
  }
}

bool tryInitBNO(TwoWire &wireBus, uint8_t addr, const char* busName) {
  Serial.print(Attempting Adafruit_BNO08x::begin_I2C(0x);
  Serial.print(addr, HEX);
  Serial.print() on );
  Serial.print(busName);
  Serial.print(... );

  if (bno08x.begin_I2C(addr, &wireBus)) {
    Serial.println(SUCCESS!);
    return true;
  } else {
    Serial.println(FAILED.);
    return false;
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);

  Serial.println(\n==============================================);
  Serial.println(Arduino UNO R4 - Dual I2C & BNO085 Test Sketch);
  Serial.println(==============================================);

  // Initialize and scan primary Wire bus (Standard Pins: A4/A5 or SDA/SCL headers)
  Wire.begin();
  scanBus(Wire, Wire (Pins A4/A5 or SDA/SCL header));

  // Initialize and scan Wire1 bus (Onboard Qwiic connector on Uno R4 WiFi)
  #if defined(ARDUINO_UNOR4_WIFI) || defined(Wire1)
  Wire1.begin();
  scanBus(Wire1, Wire1 (Onboard Qwiic Connector));
  #endif

  Serial.println(\n--- Testing BNO085 Library Initialization ---);
  bool initialized = false;

  // Try standard Wire bus at 0x4A and 0x4B
  if (tryInitBNO(Wire, 0x4A, Wire (Header))) initialized = true;
  else if (tryInitBNO(Wire, 0x4B, Wire (Header))) initialized = true;

  #if defined(ARDUINO_UNOR4_WIFI) || defined(Wire1)
  // Try Qwiic Wire1 bus at 0x4A and 0x4B
  if (!initialized) {
    if (tryInitBNO(Wire1, 0x4A, Wire1 (Qwiic))) initialized = true;
    else if (tryInitBNO(Wire1, 0x4B, Wire1 (Qwiic))) initialized = true;
  }
  #endif

  if (!initialized) {
    Serial.println(\n[!] Could not initialize BNO085.);
    Serial.println(Troubleshooting Checklist:);
    Serial.println( 1. If using Qwiic: ensure you are checking Wire1.);
    Serial.println( 2. If using Jumpers: ensure SDA->SDA, SCL->SCL, 3.3V/5V->VCC, GND->GND.);
    Serial.println( 3. For generic/purple boards: make sure PS0 and PS1 are tied to GND (I2C mode).);
    Serial.println( 4. Verify Adafruit_BNO08x library is installed in Arduino IDE.);
  } else {
    Serial.println(\n[+] BNO085 initialized successfully! Enabling game rotation vector...);
    if (!bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 50000)) { // 50ms interval (20Hz)
      Serial.println(Could not enable report!);
    }
  }
}

void loop() {
  if (bno08x.wasReset()) {
    Serial.println(Sensor was reset);
    bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 50000);
  }

  if (bno08x.getSensorEvent(&sensorValue)) {
    if (sensorValue.sensorId == SH2_GAME_ROTATION_VECTOR) {
      Serial.print(Quaternion: r=);
      Serial.print(sensorValue.un.gameRotationVector.real, 3);
      Serial.print( i=);
      Serial.print(sensorValue.un.gameRotationVector.i, 3);
      Serial.print( j=);
      Serial.print(sensorValue.un.gameRotationVector.j, 3);
      Serial.print( k=);
      Serial.println(sensorValue.un.gameRotationVector.k, 3);
    }
  }

  delay(50);
}
