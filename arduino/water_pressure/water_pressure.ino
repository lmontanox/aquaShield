/*
 * Robot Roller Control Firmware (CNC Shield v3 + Arduino Uno R4 WiFi)
 * 3 Stepper Motors:
 *  - X & Y Steppers: Locomotion (move forward/backward)
 *  - Z Stepper: Nozzle sweeper (sweeps spray nozzle side-to-side)
 * Uses AccelStepper for motor calculations.
 * Uses Hardware Timer Interrupts (FspTimer) for ultra-smooth step timing,
 * completely immune to serial print delays and Wi-Fi traffic stutters.
 */

#include <WiFiS3.h>
#include <EEPROM.h>
#include <ArduinoOTA.h>
#include <AccelStepper.h>
#include <Adafruit_BNO08x_RVC.h>
#include "FspTimer.h"

// CNC Shield Pin Definitions
#define MOTORY_PIN_STEP 3
#define MOTORY_PIN_DIR 6
#define MOTORX_PIN_STEP 2
#define MOTORX_PIN_DIR 5
#define ENABLE_PIN 8 // CNC Shield Enable (Active LOW)
#define STEERING_INNER_FACTOR 0.25 // Inner wheel speed/step factor for smooth pivot/curve turns (25%)

// BNO085 IMU Definition & Physical Geometry (UART RVC Mode via Serial1)
#define BNO08X_RESET -1
Adafruit_BNO08x_RVC rvc;
BNO08x_RVC_Data heading;
bool imuPresent = false;

// Geometric Offset: IMU is ~230 cm behind the main drive roller axis.
// NOTE: Yaw is an angular orientation — the same for the whole rigid body regardless
// of where the IMU is mounted. This offset is relevant for lateral position estimation only.
const float IMU_REAR_OFFSET_CM = 230.0;

// Two-phase IMU turn speeds and thresholds:
// Phase 1 (far from target): Fast approach
// Phase 2 (close to target): Slow creep — stops cleanly at the exact heading
const float TURN_FAST_SPEED  = 0.40f; // 40% of maxSpeed during fast approach phase
const float TURN_CREEP_SPEED = 0.12f; // 12% of maxSpeed during final creep phase
const float TURN_PHASE2_DEG  = 15.0f; // Enter creep phase when within 15° of target
const float TURN_DONE_DEG    = 1.5f;  // Accept turn as complete within ±1.5°

// Robot physical geometry
// Axle width = distance between the two drive wheel contact points (cm)
const float AXLE_WIDTH_CM = 280.0f;

// IMU Heading and PID Straight-Line Tracking Variables
float currentYawDegrees = 0.0;
float targetHeadingDegrees = 0.0;
float absoluteStartHeading = 0.0; // Captures the exact initial angle when START is sent
bool imuHeadingLock = false;

// PI controller for straight-line heading correction
// Kp: proportional gain — how aggressively to correct current error
// Ki: integral gain    — eliminates permanent drift from mechanical motor bias
float pidKp = 0.12;   // Proportional gain (increase if still drifting, decrease if oscillating)
float pidKi = 0.004;  // Integral gain (slowly cancels constant mechanical bias)
float pidIntegral = 0.0;
const float PID_INTEGRAL_CLAMP = 0.5; // Prevent windup (max integral contribution ±50% speed diff)
unsigned long lastPidTime = 0; // For time-delta integration

// Function to normalize angle differences to [-180, +180] degrees
float normalizeAngleDeg(float angle) {
  while (angle > 180.0) angle -= 360.0;
  while (angle < -180.0) angle += 360.0;
  return angle;
}

// IMU debug heartbeat variables
unsigned long lastImuDebugTime = 0;
unsigned long imuEventCount = 0;

// Function to update IMU sensor reading - called every loop()
bool updateIMU() {
  if (!imuPresent) return false;

  bool got = false;
  // Drain all pending RVC packets so the Serial1 buffer never overflows
  while (rvc.read(&heading)) {
    imuEventCount++;
    got = true;
    // RVC mode provides yaw directly in degrees (-180 to +180)
    currentYawDegrees = heading.yaw;
  }

  // Print IMU heartbeat to Serial every 5 seconds for diagnostics
  unsigned long now = millis();
  if (now - lastImuDebugTime >= 5000) {
    lastImuDebugTime = now;
    Serial.print("IMU HEARTBEAT: yaw="); Serial.print(currentYawDegrees);
    Serial.print(" deg | pitch="); Serial.print(heading.pitch);
    Serial.print(" deg | roll="); Serial.print(heading.roll);
    Serial.print(" deg | events="); Serial.print(imuEventCount);
    Serial.println(" (since last heartbeat)");
    imuEventCount = 0;
  }

  return got;
}

// WiFi Server
WiFiServer server(80);

// Default Access Point Settings (AP Mode)
#define AP_SSID "AquaShield_AP"
#define AP_PASS "12345678" // Must be at least 8 characters

// Hardware Timer Instance for motor stepping interrupts
FspTimer stepperTimer;

// EEPROM Storage Configuration (Structure version RBT2)
struct RobotConfig {
  char ssid[33];
  char password[65];
  char magic[5]; // Now uses "RBT3" to avoid structural collisions
  
  // Motor parameters
  float areaLength;
  float areaWidth;
  float strokeSize;
  float eSteps;
  long turnSteps90;
  long stepsToMoveHead;
  float maxSpeed;
  float acceleration;
  float maxSpeedHead;
  float accelerationHead;

  // Wi-Fi Mode Preference
  bool forceAP;
};

RobotConfig config;
bool has_wifi_config = false;
unsigned long last_status_time = 0;
const unsigned long status_interval = 500; // print status every 500ms for responsiveness

// Create AccelStepper instances
AccelStepper stepperY(AccelStepper::DRIVER, MOTORY_PIN_STEP, MOTORY_PIN_DIR);
AccelStepper stepperX(AccelStepper::DRIVER, MOTORX_PIN_STEP, MOTORX_PIN_DIR);

// State Machine Variables (volatile because they are accessed in ISR / main loop)
enum RobotState { IDLE, M_FWD_1, TURN_R_1, M_STRK_1, TURN_R_2, M_FWD_2, TURN_L_1, M_STRK_2, TURN_L_2, COMPLETED, IMU_TURN };
volatile RobotState robotState = IDLE;
volatile bool autoRunning = false;
volatile float accumulatedWidth = 0.0;
volatile int headLaps = 0; // Keeping headLaps to avoid breaking other references just in case
volatile long targetZPosition = 0;

// IMU Closed-Loop Turning state tracking
float imuTurnTargetHeading = 0.0;
float imu360StartHeading = 0.0;   // Records yaw at the start of a 360° turn
RobotState nextStateAfterTurn = IDLE;
bool performing360Turn = false;

// Steering nudge variables
volatile bool steeringActive = false;
volatile char steeringMotor = ' ';
volatile long steeringEndPos = 0;
volatile bool steerStopY = false;
volatile bool steerStopX = false;

// Cached Wi-Fi variables
int currentWifiStatus = WL_DISCONNECTED;
unsigned long last_wifi_status_check = 0;
unsigned long last_wifi_client_check = 0;
unsigned long last_serial_check = 0;

// Function prototypes
extern const char INDEX_HTML[] PROGMEM;
void readConfig();
void saveConfig();
void applyMotorSettings();
void clearCredentials();
void tryWifiConnect();
void startAP();
void handleSerialCommands();
void handleHttpClient();
void sendJsonStatus(WiFiClient &client);
void printJsonStatus();
void processRobotState();
void setupTimer();
void checkSteeringNudge();
void processIMUHeadingCorrection();
void startIMUTurn(float deltaAngleDeg, RobotState nextState);

// Hardware timer callback: executes 15,000 times per second in the background
void timer_callback(timer_callback_args_t *p_args) {
  // Execute step pulse calculations for Y and Z locomotion motors if not paused by steering hold
  if (!steerStopY) stepperY.run();
  if (!steerStopX) stepperX.run();
}

// Initialize BNO085 in UART RVC mode via Serial1 (pins 0=RX, 1=TX on Uno R4)
bool performIMUProbe() {
  imuPresent = false;
  Serial.println("IMU: Initializing BNO085 in UART RVC mode on Serial1 (Pin 0)...");
  Serial1.begin(115200);
  delay(100);
  if (rvc.begin(&Serial1)) {
    Serial.println("IMU SUCCESS: BNO085 RVC detected on Serial1!");
    imuPresent = true;
  } else {
    Serial.println("IMU WARNING: No data on Serial1 yet. Will keep trying in loop.");
    // Optimistic: begin() may return false on first call if no packet has arrived yet.
    // Mark as present and let updateIMU() confirm data arrives.
    imuPresent = true;
  }
  return imuPresent;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("\n--- Robot Roller Control Center Booting ---");

  // Set CNC Shield Enable pin
  pinMode(ENABLE_PIN, OUTPUT);
  digitalWrite(ENABLE_PIN, HIGH); // Default DISABLED (steppers off)

  // Configure Stepper Pins as OUTPUT explicitly
  pinMode(MOTORY_PIN_STEP, OUTPUT);
  pinMode(MOTORY_PIN_DIR, OUTPUT);
  pinMode(MOTORX_PIN_STEP, OUTPUT);
  pinMode(MOTORX_PIN_DIR, OUTPUT);

  // Initialize BNO085 in UART RVC mode on Serial1 (Pin 0 = RX, Pin 1 = TX)
  // The BNO085 must be wired in RVC/Vacuum mode: PS1=HIGH, PS0=LOW, UART TX -> Arduino Pin 0 (RX)
  performIMUProbe();

  if (!imuPresent) {
    Serial.println("IMU WARNING: BNO085 not detected. Operating in open-loop mode.");
  }

  // Read config from EEPROM and migrate if needed
  readConfig();

  // Apply motor configurations
  applyMotorSettings();

  // Reset positions
  stepperY.setCurrentPosition(0);
  stepperX.setCurrentPosition(0);

  // Setup the hardware timer interrupt for smooth step execution
  setupTimer();

  // Wi-Fi initialization
  if (has_wifi_config && !config.forceAP) {
    Serial.print("Saved Wi-Fi configuration found. SSID: ");
    Serial.println(config.ssid);
    tryWifiConnect();
  } else {
    if (config.forceAP) {
      Serial.println("Wi-Fi configuration found but AP Mode is forced.");
    } else {
      Serial.println("No Wi-Fi configuration found in EEPROM.");
    }
    Serial.println("Defaulting to Access Point.");
    startAP();
  }
  
  currentWifiStatus = WiFi.status();
}

bool isManualJoggingStraight = false;

void processIMUHeadingCorrection() {
  if (!imuPresent) return;

  // 1. Update IMU readings
  updateIMU();

  // 2. Closed-Loop IMU Turning Check
  if (robotState == IMU_TURN) {
    float diff    = normalizeAngleDeg(currentYawDegrees - imuTurnTargetHeading);
    float absDiff = abs(diff);

    // ---- Helper: dynamically adjust turn speed based on proximity to target ----
    // Phase 1 (far away): fast approach  →  Phase 2 (close): slow creep
    // This prevents the motor from blowing past the target due to rotational inertia.
    if (!performing360Turn) {
      if (absDiff > TURN_PHASE2_DEG) {
        setSteeringSpeeds(TURN_FAST_SPEED, TURN_FAST_SPEED);   // Fast approach
      } else {
        setSteeringSpeeds(TURN_CREEP_SPEED, TURN_CREEP_SPEED); // Slow creep
      }
    }

    if (performing360Turn) {
      // For a 360° turn: require passing the halfway mark before accepting arrival.
      static bool passed180 = false;
      float traveledSoFar = normalizeAngleDeg(currentYawDegrees - imu360StartHeading);
      if (!passed180 && abs(traveledSoFar) >= 90.0) {
        passed180 = true;
      }
      if (passed180 && absDiff <= TURN_DONE_DEG) {
        passed180 = false;
        stepperY.stop();
        stepperX.stop();
        setSteeringSpeeds(1.0, 1.0);
        performing360Turn = false;
        robotState = IDLE;
        autoRunning = false;
        digitalWrite(ENABLE_PIN, HIGH);
        Serial.println("IMU TURN: 360-degree rotation complete. System returned to IDLE.");
      }
    } else {
      if (absDiff <= TURN_DONE_DEG) {
        stepperY.stop();
        stepperX.stop();
        setSteeringSpeeds(1.0, 1.0);
        // Note: targetHeadingDegrees is NOT set here. processRobotState() will
        // immediately assign the correct ABSOLUTE heading for the next straight move.
        // Setting it here to currentYawDegrees would be wrong: it would make the PI
        // fight the motor deceleration using a stale heading instead of the absolute grid.
        robotState = nextStateAfterTurn;
        imuHeadingLock = false; // Keep lock off until processRobotState sets the absolute target
        pidIntegral = 0.0;
        Serial.print("IMU TURN: Complete! heading="); Serial.print(currentYawDegrees);
        Serial.print("° (target="); Serial.print(imuTurnTargetHeading);
        Serial.print("°, error="); Serial.print(diff); Serial.println("°)");
      }
    }
    return;
  }

  // 3. Straight Line PI Heading Correction
  if (imuHeadingLock && (autoRunning || isManualJoggingStraight)) {
    static bool decelSyncDone = false;
    bool yDone = (stepperY.distanceToGo() == 0);
    bool zDone = (stepperX.distanceToGo() == 0);

    if (yDone && zDone) {
      // Both motors stopped naturally — clean end of pass
      isManualJoggingStraight = false;
      pidIntegral = 0.0;
      decelSyncDone = false;

    } else if (yDone != zDone) {
      // With decel sync, this should rarely trigger. But if one skips a step:
      stepperY.stop();
      stepperX.stop();
      pidIntegral = 0.0;
      isManualJoggingStraight = false;
      decelSyncDone = false;
      Serial.print("PI SYNC STOP (failsafe): Y distToGo="); Serial.print(stepperY.distanceToGo());
      Serial.print(" Z distToGo="); Serial.println(stepperX.distanceToGo());

    } else {
      long distY = abs(stepperY.distanceToGo());
      long distZ = abs(stepperX.distanceToGo());
      long maxDist = max(distY, distZ);

      // Deceleration typically requires ~500 steps (v^2/2a = 1000^2 / 2000 = 500).
      // When we get close, we FREEZE the PI controller and average out the remaining steps.
      // This forces both motors to enter the AccelStepper deceleration phase with EXACTLY
      // the same distance and speed, meaning they brake perfectly straight with zero swerve.
      if (maxDist < 800) {
        if (!decelSyncDone) {
          long avgDist = (distY + distZ) / 2;
          stepperY.move(stepperY.distanceToGo() > 0 ? avgDist : -avgDist);
          stepperX.move(stepperX.distanceToGo() > 0 ? avgDist : -avgDist);
          stepperY.setMaxSpeed(config.maxSpeed);
          stepperX.setMaxSpeed(config.maxSpeed);
          decelSyncDone = true;
          Serial.println("PI: Decel sync engaged. Swerve prevented.");
        }
      } else {
        decelSyncDone = false;
        
        // CONTINUOUS STEP CONCILIATOR
        // The PI controller alters motor speeds, which causes their remaining distance targets
        // to drift apart over time. If a wheel struggles/slips, the PI fixes the heading by
        // delaying the other wheel, but AccelStepper's fixed target would still demand the lost steps later.
        // By continuously averaging their remaining distance, the robot's geometric center perfectly
        // targets the correct distance, gracefully absorbing and distributing any lost or delayed steps!
        static unsigned long lastConciliateTime = 0;
        if (millis() - lastConciliateTime > 500) {
          lastConciliateTime = millis();
          if (abs(distY - distZ) > 50) {
            long avgDist = (distY + distZ) / 2;
            stepperY.move(stepperY.distanceToGo() > 0 ? avgDist : -avgDist);
            stepperX.move(stepperX.distanceToGo() > 0 ? avgDist : -avgDist);
            Serial.print("PI CONCILIATOR: Re-aligned steps. Gap was ");
            Serial.print(abs(distY - distZ));
            Serial.print(" steps. New target: ");
            Serial.println(avgDist);
          }
        }

        // Both still running in cruise phase — apply PI correction
        unsigned long now = millis();
        float dt = (now - lastPidTime) / 1000.0f;
        if (dt <= 0.0f || dt > 0.5f) dt = 0.05f;
        lastPidTime = now;

        float headingError = normalizeAngleDeg(currentYawDegrees - targetHeadingDegrees);

        pidIntegral += headingError * dt;
        pidIntegral = constrain(pidIntegral, -PID_INTEGRAL_CLAMP / pidKi, PID_INTEGRAL_CLAMP / pidKi);

        float correction = (pidKp * headingError) + (pidKi * pidIntegral);

        // Error > 0 (drifted right/CW): slow LEFT wheel (Y), speed RIGHT (Z) → turns back left ✓
        // Error < 0 (drifted left/CCW): speed LEFT wheel (Y), slow RIGHT (Z) → turns back right ✓
        float factorY = constrain(1.0f - correction, 0.3f, 1.7f);
        float factorZ = constrain(1.0f + correction, 0.3f, 1.7f);

        stepperY.setMaxSpeed(config.maxSpeed * factorY);
        stepperX.setMaxSpeed(config.maxSpeed * factorZ);
      }
    }
  }
}

void startIMUTurn(float deltaAngleDeg, RobotState nextState) {
  if (imuPresent) {
    updateIMU();
    imuHeadingLock = false;
    imu360StartHeading = currentYawDegrees; // Always record where we started
    // For a true 360° turn, target = start heading (the halfway-crossing guard handles completion)
    // For 90° turns, target = start + delta (normalized)
    imuTurnTargetHeading = normalizeAngleDeg(currentYawDegrees + deltaAngleDeg);
    nextStateAfterTurn = nextState;
    robotState = IMU_TURN;
    
    // Start turn at fast phase speed; processIMUHeadingCorrection() will switch to
    // creep speed automatically once within TURN_PHASE2_DEG of the target.
    setSteeringSpeeds(TURN_FAST_SPEED, TURN_FAST_SPEED);
    long turnDirection = (deltaAngleDeg > 0) ? 1 : -1;
    long maxTurnSteps = 50000; // Safe upper bound for steps while monitoring IMU heading
    stepperY.move(turnDirection * maxTurnSteps);
    stepperX.move(turnDirection * maxTurnSteps);
    
    Serial.print("IMU TURN: Starting turn of "); Serial.print(deltaAngleDeg);
    Serial.print(" deg. Start heading="); Serial.print(imu360StartHeading);
    Serial.print(" Target heading="); Serial.println(imuTurnTargetHeading);
  } else {
    // Open loop fallback using step counts if IMU is not present
    setSteeringSpeeds(0.5, 0.5);
    long steps = (deltaAngleDeg / 90.0) * config.turnSteps90;
    stepperY.move(steps);
    stepperX.move(steps);
    robotState = nextState;
  }
}




// Measurement Tool Variables
volatile bool measureAreaActive = false;
volatile bool measureStraightActive = false;
volatile float measuredLengthCm = 0.0;
volatile float measuredWidthCm = 0.0;
volatile float measuredStraightCm = 0.0;
volatile float measureStartHeading = 0.0;
volatile long measureLastMotorY = 0;
volatile long measureLastMOTORX = 0;

void processMeasurements() {
  long curY = stepperY.currentPosition();
  long curZ = stepperX.currentPosition();
  long dY = curY - measureLastMotorY;
  long dZ = curZ - measureLastMOTORX;
  measureLastMotorY = curY;
  measureLastMOTORX = curZ;

  if (dY == 0 && dZ == 0) return;

  // Z is inverted, so forward is dY > 0 and dZ < 0
  float dSteps = (dY - dZ) / 2.0; 
  float dCm = dSteps / (float)config.eSteps;

  if (measureAreaActive) {
    float diff = normalizeAngleDeg(currentYawDegrees - measureStartHeading);
    // If facing roughly along the starting axis (0 or 180 deg) -> Length
    // If facing roughly perpendicular (+/- 90 deg) -> Width
    float absDiff = abs(diff);
    if (absDiff < 45.0 || absDiff > 135.0) {
      measuredLengthCm += abs(dCm);
    } else {
      measuredWidthCm += abs(dCm);
    }
  }
  if (measureStraightActive) {
    measuredStraightCm += abs(dCm);
  }
}

void loop() {
  // 1a. Drain IMU events aggressively to prevent Qwiic Wire1 FIFO overrun
  if (imuPresent) {
    updateIMU();
  }

  // 1b. Process IMU sensor update and heading correction
  processIMUHeadingCorrection();

  // 1c. Process motor state changes and limits
  processRobotState();

  // 1d. Check and process active steering nudges
  checkSteeringNudge();

  // 1e. Update measurements
  processMeasurements();

  unsigned long now = millis();

  // 2. Query WiFi status periodically when idle
  if (!autoRunning && (now - last_wifi_status_check >= 5000)) {
    currentWifiStatus = WiFi.status();
    last_wifi_status_check = now;
  }

  // 3. Handle serial interface (paced at 10ms intervals)
  if (now - last_serial_check >= 10) {
    handleSerialCommands();
    last_serial_check = now;
  }

  // 4. Handle Wi-Fi HTTP requests with yield protection for I2C
  if (currentWifiStatus == WL_CONNECTED || currentWifiStatus == WL_AP_LISTENING || currentWifiStatus == WL_AP_CONNECTED || currentWifiStatus == 7 || currentWifiStatus == 8) {
    unsigned long check_interval = autoRunning ? 200 : 50;
    if (now - last_wifi_client_check >= check_interval) {
      handleHttpClient();
      last_wifi_client_check = now;
      if (imuPresent) updateIMU(); // Drain IMU immediately after WiFi handling
    }
  }

  // 5. Periodically stream telemetry JSON (paced at 500ms intervals)
  if (now - last_status_time >= status_interval) {
    printJsonStatus();
    last_status_time = now;
  }
}

// Setup GPT/AGT Hardware Timer Interrupt on the RA4M1 chip
void setupTimer() {
  uint8_t timer_type = GPT_TIMER; // Use General PWM Timer
  int8_t channel = FspTimer::get_available_timer(timer_type);
  if (channel < 0) {
    timer_type = AGT_TIMER; // Fall back to Asynchronous General Purpose Timer
    channel = FspTimer::get_available_timer(timer_type);
  }
  
  if (channel >= 0) {
    // Set frequency to 15,000 Hz (checks/steps every 66.6 microseconds)
    bool ok = stepperTimer.begin(TIMER_MODE_PERIODIC, timer_type, channel, 15000.0, 0.0, timer_callback);
    if (ok) {
      stepperTimer.setup_overflow_irq();
      stepperTimer.open();
      stepperTimer.start();
      Serial.println("SYSTEM: Hardware timer interrupt started successfully at 15kHz.");
    } else {
      Serial.println("SYSTEM ERROR: Failed to begin hardware timer.");
    }
  } else {
    Serial.println("SYSTEM ERROR: No hardware timers available.");
  }
}

// Read configuration from EEPROM with auto-migration from older structures
void readConfig() {
  EEPROM.get(0, config);
  
  // 1. Check for current version format "RBT3"
  if (strcmp(config.magic, "RBT3") == 0) {
    has_wifi_config = (config.ssid[0] != '\0');
    config.ssid[32] = '\0';
    config.password[64] = '\0';
  } 
  // 2. Check for old format "RBT2" and migrate
  else if (strcmp(config.magic, "RBT2") == 0) {
    has_wifi_config = (config.ssid[0] != '\0');
    config.ssid[32] = '\0';
    config.password[64] = '\0';
    config.forceAP = false;
    strcpy(config.magic, "RBT3");
    EEPROM.put(0, config);
    Serial.println("EEPROM MIGRATE: Migrated RBT1 to RBT2. Defaults applied.");
  }
  // 3. Check for old water pressure structure "WIFI" and auto-migrate credentials
  else if (strcmp(config.magic, "WIFI") == 0) {
    has_wifi_config = (config.ssid[0] != '\0');
    config.ssid[32] = '\0';
    config.password[64] = '\0';
    
    // Set standard default motor parameters (fixing uninitialized values)
    config.areaLength = 100.0;
    config.areaWidth = 100.0;
    config.strokeSize = 10.0;
    config.eSteps = 100.0;
    config.turnSteps90 = 800;
    config.stepsToMoveHead = 19000;
    config.maxSpeed = 4000.0;
    config.acceleration = 2000.0;
    config.maxSpeedHead = 5000.0;
    config.accelerationHead = 5000.0;
    config.forceAP = false;
    strcpy(config.magic, "RBT3"); // Upgrade version signature
    
    // Overwrite old layout in EEPROM
    EEPROM.put(0, config);
    Serial.println("EEPROM MIGRATE: Migrated SSID/Pass and populated default motor parameters.");
  }
  // 4. Brand new setup (no valid EEPROM signature)
  else {
    has_wifi_config = false;
    memset(&config, 0, sizeof(config));
    
    config.areaLength = 100.0;
    config.areaWidth = 100.0;
    config.strokeSize = 10.0;
    config.eSteps = 100.0;
    config.turnSteps90 = 800;
    config.stepsToMoveHead = 19000;
    config.maxSpeed = 4000.0;
    config.acceleration = 2000.0;
    config.maxSpeedHead = 5000.0;
    config.accelerationHead = 5000.0;
    config.forceAP = false;
    strcpy(config.magic, "RBT3");
  }
}

// Save configuration to EEPROM
void saveConfig() {
  strcpy(config.magic, "RBT3"); // Force correct magic
  EEPROM.put(0, config);
  applyMotorSettings();
}

// Apply current configuration variables to AccelStepper objects
void applyMotorSettings() {
  // Check for NaN or invalid configuration to protect drivers
  if (isnan(config.maxSpeed) || config.maxSpeed <= 0) config.maxSpeed = 4000.0;
  if (isnan(config.acceleration) || config.acceleration <= 0) config.acceleration = 2000.0;
  if (isnan(config.maxSpeedHead) || config.maxSpeedHead <= 0) config.maxSpeedHead = 5000.0;
  if (isnan(config.accelerationHead) || config.accelerationHead <= 0) config.accelerationHead = 5000.0;

  if (config.areaLength <= 0) config.areaLength = 100.0;
  if (config.areaWidth <= 0) config.areaWidth = 100.0;
  if (config.strokeSize <= 0) config.strokeSize = 10.0;
  if (config.eSteps <= 0) config.eSteps = 100.0;
  if (config.turnSteps90 <= 0) config.turnSteps90 = 800;
  if (config.stepsToMoveHead <= 0) config.stepsToMoveHead = 19000;

  // Locomotion Steppers Y and Z
  stepperY.setMaxSpeed(config.maxSpeed);
  stepperY.setAcceleration(config.acceleration);
  stepperX.setMaxSpeed(config.maxSpeed);
  stepperX.setAcceleration(config.acceleration);
}

// Helper to set temporary steering speeds and accelerations for curve/pivot turns
void setSteeringSpeeds(float speedYFactor, float speedZFactor) {
  stepperY.setMaxSpeed(config.maxSpeed * speedYFactor);
  stepperY.setAcceleration(config.acceleration * speedYFactor);
  stepperX.setMaxSpeed(config.maxSpeed * speedZFactor);
  stepperX.setAcceleration(config.acceleration * speedZFactor);
}

// Check and process active steering nudges (restoring full speed once the nudge distance is covered)
void checkSteeringNudge() {
  if (steeringActive) {
    if (steeringMotor == 'Y') {
      long current = stepperY.currentPosition();
      long dist = stepperY.distanceToGo();
      
      bool movingForward = (dist > 0);
      bool done = false;
      
      if (dist == 0) {
        done = true;
      } else if (movingForward && (current >= steeringEndPos)) {
        done = true;
      } else if (!movingForward && (current <= steeringEndPos)) {
        done = true;
      }
      
      if (done) {
        stepperY.setMaxSpeed(config.maxSpeed);
        stepperY.setAcceleration(config.acceleration);
        steeringActive = false;
        Serial.println("STEERING: Left steer complete. Y returned to full speed.");
      }
    }
    else if (steeringMotor == 'Z') {
      long current = stepperX.currentPosition();
      long dist = stepperX.distanceToGo();
      
      // Z is mirrored, so moving forward means dist is negative
      bool movingForward = (dist < 0);
      bool done = false;
      
      if (dist == 0) {
        done = true;
      } else if (movingForward && (current <= steeringEndPos)) {
        done = true;
      } else if (!movingForward && (current >= steeringEndPos)) {
        done = true;
      }
      
      if (done) {
        stepperX.setMaxSpeed(config.maxSpeed);
        stepperX.setAcceleration(config.acceleration);
        steeringActive = false;
        Serial.println("STEERING: Right steer complete. Z returned to full speed.");
      }
    }
  }
}

// Clear EEPROM credentials and restore default config
void clearCredentials() {
  memset(&config, 0, sizeof(config));
  
  config.areaLength = 30.0;
  config.areaWidth = 50.0;
  config.strokeSize = 5.0;
  config.eSteps = 100.0;
  config.turnSteps90 = 2000;
  config.maxSpeed = 4000.0;
  config.acceleration = 2000.0;
  config.maxSpeedHead = 5000.0;
  config.accelerationHead = 5000.0;
  config.forceAP = false;
  strcpy(config.magic, "RBT3");
  
  EEPROM.put(0, config);
  has_wifi_config = false;
  
  Serial.println("SUCCESS: Config cleared and defaults restored.");
  WiFi.disconnect();
}

// Attempt to connect to Wi-Fi
void tryWifiConnect() {
  Serial.print("Connecting to Wi-Fi SSID: ");
  Serial.println(config.ssid);
  
  WiFi.setHostname("RobotRollerController");
  WiFi.disconnect();
  delay(500);
  WiFi.begin(config.ssid, config.password);

  int retries = 0;
  while (WiFi.status() != WL_CONNECTED && retries < 10) {
    delay(1000);
    Serial.print(".");
    retries++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nSUCCESS: Connected to Wi-Fi!");
    Serial.print("IP Address: ");
    Serial.println(WiFi.localIP());
    server.begin();
  } else {
    Serial.println("\nERROR: Failed to connect to Wi-Fi. Falling back to Access Point.");
    startAP();
  }
  
  currentWifiStatus = WiFi.status();
}

void startAP() {
  Serial.println("\nStarting Access Point mode...");
  WiFi.disconnect();
  delay(500);
  
  int status = WiFi.beginAP(AP_SSID, AP_PASS);
  if (status == WL_AP_LISTENING) {
    Serial.println("SUCCESS: Access Point created!");
    Serial.print("SSID: ");
    Serial.println(AP_SSID);
    Serial.print("IP Address: ");
    Serial.println(WiFi.localIP());
    server.begin();
  } else {
    Serial.println("ERROR: Failed to create Access Point.");
  }
  currentWifiStatus = WiFi.status();
}

// Non-Blocking State Machine for Motor Control
// Cleaning path (boustrophedon with arc U-turns):
//
//   Start
//   ↑ M_FWD_1 (forward pass, IMU-locked straight)
//   ╭──── ARC_CW: smooth CW 180° arc, advances one stroke width to the right
//   ↓ M_FWD_2 (return pass, IMU-locked straight)
//   ╰──── ARC_CCW: smooth CCW 180° arc, advances one stroke width to the right
//   ↑ M_FWD_1 again ...
//
// Non-Blocking State Machine for Motor Control
// Cleaning path (boustrophedon with square U-turns):
//
//   Start
//   ↑ M_FWD_1 (forward pass, locked to absoluteStartHeading)
//   → TURN_R_1 (90° CW)
//   → M_STRK_1 (stroke pass, locked to absoluteStartHeading + 90°)
//   → TURN_R_2 (90° CW)
//   ↓ M_FWD_2 (return pass, locked to absoluteStartHeading + 180°)
//   ← TURN_L_1 (90° CCW)
//   ← M_STRK_2 (stroke pass, locked to absoluteStartHeading + 90°)
//   ← TURN_L_2 (90° CCW)
//   ↑ M_FWD_1 again ...
//
void processRobotState() {
  if (autoRunning) {
    digitalWrite(ENABLE_PIN, LOW);

    if (accumulatedWidth >= config.areaWidth) {
      autoRunning = false;
      robotState = COMPLETED;
      digitalWrite(ENABLE_PIN, HIGH);
      Serial.println("TELEMETRY: Target area reached. Run completed.");
      return;
    }

    if (stepperY.distanceToGo() == 0 && stepperX.distanceToGo() == 0) {
      setSteeringSpeeds(1.0, 1.0);
      steeringActive = false;
      stepperY.setCurrentPosition(0);
      stepperX.setCurrentPosition(0);

      long fwdSteps = (long)(config.areaLength * config.eSteps);
      long strokeSteps = (long)(config.strokeSize * config.eSteps);

      switch (robotState) {
        case IDLE:
        case TURN_L_2:
          // Start or resume forward pass — lock to exactly the original start heading
          if (imuPresent) {
            targetHeadingDegrees = absoluteStartHeading;
            imuHeadingLock = true;
            pidIntegral = 0.0;
            lastPidTime = millis();
          }
          stepperY.moveTo(fwdSteps);
          stepperX.moveTo(-fwdSteps);
          robotState = M_FWD_1;
          Serial.println("SEQ: Forward pass started.");
          break;

        case M_FWD_1:
          startIMUTurn(90.0, TURN_R_1); // 90 deg CW
          break;

        case TURN_R_1:
          // End of first 90 deg turn. Drive the stroke line.
          // Lock to exactly original + 90 to prevent drift!
          if (imuPresent) {
            targetHeadingDegrees = normalizeAngleDeg(absoluteStartHeading + 90.0f);
            imuHeadingLock = true;
            pidIntegral = 0.0;
            lastPidTime = millis();
          }
          stepperY.moveTo(strokeSteps);
          stepperX.moveTo(-strokeSteps);
          accumulatedWidth += config.strokeSize;
          robotState = M_STRK_1;
          Serial.println("SEQ: Stroke 1 started.");
          break;

        case M_STRK_1:
          startIMUTurn(90.0, TURN_R_2); // 90 deg CW
          break;

        case TURN_R_2:
          // Arc done → start return pass — lock to exactly (original + 180) degrees
          if (imuPresent) {
            targetHeadingDegrees = normalizeAngleDeg(absoluteStartHeading + 180.0f);
            imuHeadingLock = true;
            pidIntegral = 0.0;
            lastPidTime = millis();
          }
          stepperY.moveTo(fwdSteps);
          stepperX.moveTo(-fwdSteps);
          robotState = M_FWD_2;
          Serial.println("SEQ: Return pass started.");
          break;

        case M_FWD_2:
          startIMUTurn(-90.0, TURN_L_1); // 90 deg CCW
          break;

        case TURN_L_1:
          // End of first 90 deg CCW turn. Drive the stroke line.
          // Lock to exactly original + 90
          if (imuPresent) {
            targetHeadingDegrees = normalizeAngleDeg(absoluteStartHeading + 90.0f);
            imuHeadingLock = true;
            pidIntegral = 0.0;
            lastPidTime = millis();
          }
          stepperY.moveTo(strokeSteps);
          stepperX.moveTo(-strokeSteps);
          accumulatedWidth += config.strokeSize;
          robotState = M_STRK_2;
          Serial.println("SEQ: Stroke 2 started.");
          break;

        case M_STRK_2:
          startIMUTurn(-90.0, TURN_L_2); // 90 deg CCW
          break;

        default:
          break;
      }
    }
  } else {
    if (stepperY.distanceToGo() == 0 && stepperX.distanceToGo() == 0) {
      digitalWrite(ENABLE_PIN, HIGH);
    }
  }
}

// Parse Serial Command Protocols
void handleSerialCommands() {
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();

    if (input.length() == 0) return;

    if (input.equals("START")) {
      autoRunning = true;
      if (robotState == COMPLETED) {
        accumulatedWidth = 0.0;
      }
      robotState = IDLE;
      if (imuPresent) {
        updateIMU();
        absoluteStartHeading = currentYawDegrees;
        Serial.print("SUCCESS: Auto sequence started. Locked absolute heading at ");
        Serial.print(absoluteStartHeading);
        Serial.println(" degrees.");
      } else {
        Serial.println("SUCCESS: Auto sequence started (Open Loop).");
      }
    }
    else if (input.equals("STOP")) {
      autoRunning = false;
      // Stop all motors gracefully
      stepperY.stop();
      stepperX.stop();
      digitalWrite(ENABLE_PIN, HIGH); // Disable
      Serial.println("SUCCESS: System stopped.");
    }
    else if (input.equals("RESET_LAPS")) {
      accumulatedWidth = 0.0;
      Serial.println("SUCCESS: Area reset to 0.");
    }
    else if (input.equals("CLEAR")) {
      clearCredentials();
    }
    else if (input.equals("REBOOT")) {
      Serial.println("SUCCESS: Rebooting system...");
      delay(500);
      NVIC_SystemReset();
    }
    else if (input.startsWith("STEER:")) {
      // Format: STEER:DIR:STATE (e.g. STEER:L:1, STEER:R:0)
      char dir = input.charAt(6);
      int state = input.substring(8).toInt();
      if (dir == 'L') {
        steerStopY = (state == 1);
        Serial.print("SUCCESS: Steer Left "); Serial.println(state == 1 ? "Active" : "Inactive");
      } else if (dir == 'R') {
        steerStopX = (state == 1);
        Serial.print("SUCCESS: Steer Right "); Serial.println(state == 1 ? "Active" : "Inactive");
      }
    }
    else if (input.startsWith("JOG:")) {
      // Format: JOG:MOTOR:STEPS (e.g., JOG:X:1000, JOG:Z:-500)
      int colon2 = input.indexOf(':', 4);
      if (colon2 > 4) {
        char motor = input.charAt(4);
        long steps = input.substring(colon2 + 1).toInt();
        
        if (!autoRunning) {
          digitalWrite(ENABLE_PIN, LOW);
          if (motor == 'Y') {
            setSteeringSpeeds(1.0, 1.0);
            stepperY.move(steps);
            Serial.print("SUCCESS: Jogging Y: "); Serial.println(steps);
          } else if (motor == 'Z') {
            setSteeringSpeeds(1.0, 1.0);
            stepperX.move(steps);
            Serial.print("SUCCESS: Jogging Z: "); Serial.println(steps);
          } else if (motor == 'F') {
            if (imuPresent) { updateIMU(); targetHeadingDegrees = currentYawDegrees; imuHeadingLock = true; isManualJoggingStraight = true; }
            setSteeringSpeeds(1.0, 1.0);
            stepperY.move(steps);
            stepperX.move(-steps);
            Serial.print("SUCCESS: Jogging Forward/Backward: "); Serial.println(steps);
          } else if (motor == 'B') {
            if (imuPresent) { updateIMU(); targetHeadingDegrees = currentYawDegrees; imuHeadingLock = true; isManualJoggingStraight = true; }
            setSteeringSpeeds(1.0, 1.0);
            stepperY.move(-steps);
            stepperX.move(steps);
            Serial.print("SUCCESS: Jogging Backward: "); Serial.println(steps);
          } else if (motor == 'L') {
            // Check if Y and Z are currently moving
            if (stepperY.distanceToGo() != 0 || stepperX.distanceToGo() != 0) {
              // Steer Left: slow down Y for a few steps
              long steerSteps = 800; // number of steps for steering nudge
              long dir = (stepperY.distanceToGo() > 0) ? 1 : -1;
              long distanceLeft = abs(stepperY.distanceToGo());
              long actualSteerSteps = min(steerSteps, distanceLeft);
              
              if (actualSteerSteps > 50) {
                steeringActive = true;
                steeringMotor = 'Y';
                steeringEndPos = stepperY.currentPosition() + (dir * actualSteerSteps);
                stepperY.setMaxSpeed(config.maxSpeed * STEERING_INNER_FACTOR);
                stepperY.setAcceleration(config.acceleration * STEERING_INNER_FACTOR);
                Serial.print("STEERING: Slowed down Y for "); Serial.print(actualSteerSteps); Serial.println(" steps.");
              }
            } else {
              // If not moving, start moving Forward but with Left steering applied from start
              setSteeringSpeeds(STEERING_INNER_FACTOR, 1.0);
              stepperY.move(steps * STEERING_INNER_FACTOR);
              stepperX.move(-steps);
              
              steeringActive = true;
              steeringMotor = 'Y';
              steeringEndPos = stepperY.currentPosition() + min(800L, (long)(steps * STEERING_INNER_FACTOR));
              Serial.print("STEERING: Start forward and steer Left for "); Serial.print(min(800L, (long)(steps * STEERING_INNER_FACTOR))); Serial.println(" steps.");
            }
            Serial.print("SUCCESS: Jogging Turn Left: "); Serial.println(steps);
          } else if (motor == 'R') {
            // Check if Y and Z are currently moving
            if (stepperY.distanceToGo() != 0 || stepperX.distanceToGo() != 0) {
              // Steer Right: slow down Z for a few steps
              long steerSteps = 800; // number of steps for steering nudge
              long dir = (stepperX.distanceToGo() > 0) ? 1 : -1;
              long distanceLeft = abs(stepperX.distanceToGo());
              long actualSteerSteps = min(steerSteps, distanceLeft);
              
              if (actualSteerSteps > 50) {
                steeringActive = true;
                steeringMotor = 'Z';
                steeringEndPos = stepperX.currentPosition() + (dir * actualSteerSteps);
                stepperX.setMaxSpeed(config.maxSpeed * STEERING_INNER_FACTOR);
                stepperX.setAcceleration(config.acceleration * STEERING_INNER_FACTOR);
                Serial.print("STEERING: Slowed down Z for "); Serial.print(actualSteerSteps); Serial.println(" steps.");
              }
            } else {
              // If not moving, start moving Forward but with Right steering applied from start
              setSteeringSpeeds(1.0, STEERING_INNER_FACTOR);
              stepperY.move(steps);
              stepperX.move(-steps * STEERING_INNER_FACTOR);
              
              steeringActive = true;
              steeringMotor = 'Z';
              steeringEndPos = stepperX.currentPosition() - min(800L, (long)(steps * STEERING_INNER_FACTOR));
              Serial.print("STEERING: Start forward and steer Right for "); Serial.print(min(800L, (long)(steps * STEERING_INNER_FACTOR))); Serial.println(" steps.");
            }
            Serial.print("SUCCESS: Jogging Turn Right: "); Serial.println(steps);
          } else if (motor == 'A') {
            // Turn Around 360 degrees: controlled by IMU
            if (imuPresent) {
              performing360Turn = true;
              autoRunning = true;
              startIMUTurn(360.0, IDLE);
              Serial.println("SUCCESS: Executing IMU-guided 360 degree spin.");
            } else {
              setSteeringSpeeds(0.5, 0.5);
              stepperY.move(config.turnSteps90 * 4);
              stepperX.move(config.turnSteps90 * 4);
              Serial.print("SUCCESS: Jogging Open-Loop 360 Turn: "); Serial.println(config.turnSteps90 * 4);
            }
          }
        } else {
          Serial.println("ERROR: Cannot jog while auto-sequence is active.");
        }
      }
    }
    else if (input.startsWith("WIFI:")) {
      // Format: WIFI:SSID:PASSWORD
      int firstColon = input.indexOf(':', 5);
      if (firstColon > 5) {
        String ssid = input.substring(5, firstColon);
        String pass = input.substring(firstColon + 1);
        
        memset(config.ssid, 0, sizeof(config.ssid));
        memset(config.password, 0, sizeof(config.password));
        strncpy(config.ssid, ssid.c_str(), 32);
        strncpy(config.password, pass.c_str(), 64);
        strcpy(config.magic, "RBT3");
        
        saveConfig();
        tryWifiConnect();
      }
    }
    else if (input == "RESET") {
      Serial.println("SYSTEM RESET: Stopping and clearing all state.");
      autoRunning = false;
      stepperY.stop();
      stepperX.stop();
      setSteeringSpeeds(1.0, 1.0);
      robotState = IDLE;
      isManualJoggingStraight = false;
      imuHeadingLock = false;
      performing360Turn = false;
      accumulatedWidth = 0.0;
      headLaps = 0;
      digitalWrite(ENABLE_PIN, HIGH);
    }
    else if (input.startsWith("CONFIG:")) {
      int p[7];
      p[0] = input.indexOf(':', 7);
      for(int i=1; i<7; i++) {
        p[i] = input.indexOf(':', p[i-1] + 1);
      }
      
      if (p[0] > 0) {
        config.areaLength = input.substring(7, p[0]).toFloat();
        config.areaWidth = input.substring(p[0]+1, p[1]>0?p[1]:input.length()).toFloat();
        if(p[1]>0) config.strokeSize = input.substring(p[1]+1, p[2]>0?p[2]:input.length()).toFloat();
        if(p[2]>0) config.eSteps = input.substring(p[2]+1, p[3]>0?p[3]:input.length()).toFloat();
        if(p[3]>0) config.turnSteps90 = input.substring(p[3]+1, p[4]>0?p[4]:input.length()).toInt();
        if(p[4]>0) config.maxSpeed = input.substring(p[4]+1, p[5]>0?p[5]:input.length()).toFloat();
        if(p[5]>0) config.forceAP = (input.substring(p[5]+1).toInt() == 1);
        
        saveConfig();
        Serial.println("SUCCESS: Configuration updated.");
      } else {
        Serial.println("ERROR: Invalid CONFIG format.");
      }
    }
  }
}

// Handle HTTP API (Wi-Fi Dashboard connection)
void handleHttpClient() {
  WiFiClient client = server.available();
  if (client) {
    // 1. Wait up to 150ms for the first byte of HTTP data to arrive over the air
    unsigned long startWait = millis();
    while (client.connected() && !client.available() && (millis() - startWait < 150)) {
      delay(1);
    }
    
    if (client.available()) {
      String currentLine = "";
      String requestHeader = "";
      bool isFirstLine = true;
      long contentLength = 0;
      
      unsigned long timeout = millis();
      // 2. Parse request headers with a rolling 100ms timeout
      while (client.connected() && (millis() - timeout < 100)) {
        if (client.available()) {
          char c = client.read();
          timeout = millis(); // Reset timeout on every byte read!
          
          if (isFirstLine) {
            if (c != '\n' && c != '\r') {
              requestHeader += c;
            }
          } else {
            if (c != '\n' && c != '\r') {
              currentLine += c;
            }
          }

          if (c == '\n') {
            if (isFirstLine) {
              isFirstLine = false;
            } else {
              currentLine.trim();
              
              // Extract Content-Length header for file uploads
              if (currentLine.startsWith("Content-Length:")) {
                contentLength = currentLine.substring(15).toInt();
              }
              
              if (currentLine.length() == 0) {
                // End of HTTP headers reached! Process endpoints.
                
                // CORS Preflights
                if (requestHeader.startsWith("OPTIONS ")) {
                  client.println("HTTP/1.1 204 No Content");
                  client.println("Access-Control-Allow-Origin: *");
                  client.println("Access-Control-Allow-Methods: POST, GET, OPTIONS");
                  client.println("Access-Control-Allow-Headers: Content-Type, Accept");
                  client.println("Access-Control-Allow-Private-Network: true");
                  client.println("Connection: close");
                  client.println();
                  break;
                }
                
                // GET Telemetry Status
                else if (requestHeader.startsWith("GET /api/status")) {
                  client.println("HTTP/1.1 200 OK");
                  client.println("Content-Type: application/json");
                  client.println("Access-Control-Allow-Origin: *");
                  client.println("Access-Control-Allow-Private-Network: true");
                  client.println("Connection: close");
                  client.println();
                  sendJsonStatus(client);
                }
                // POST Steer Control (Wi-Fi Direct)
                else if (requestHeader.startsWith("POST /api/steer/")) {
                  int firstSlash = 16; // length of "POST /api/steer/"
                  int secondSlash = requestHeader.indexOf('/', firstSlash);
                  if (secondSlash > firstSlash) {
                    char dir = requestHeader.charAt(firstSlash);
                    int spaceIndex = requestHeader.indexOf(' ', secondSlash + 1);
                    int state = requestHeader.substring(secondSlash + 1, spaceIndex).toInt();
                    
                    if (dir == 'L') {
                      steerStopY = (state == 1);
                    } else if (dir == 'R') {
                      steerStopX = (state == 1);
                    }
                    
                    client.println("HTTP/1.1 200 OK");
                    client.println("Content-Type: application/json");
                    client.println("Access-Control-Allow-Origin: *");
                    client.println("Connection: close");
                    client.println();
                    client.println("{\"status\":\"ok\"}");
                  } else {
                    client.println("HTTP/1.1 400 Bad Request");
                    client.println("Content-Type: application/json");
                    client.println("Access-Control-Allow-Origin: *");
                    client.println("Connection: close");
                    client.println();
                    client.println("{\"status\":\"error\"}");
                  }
                } 
                // POST Jog Control (Wi-Fi Direct)
                else if (requestHeader.startsWith("POST /api/jog/")) {
                  int firstSlash = 14; // length of "POST /api/jog/"
                  int secondSlash = requestHeader.indexOf('/', firstSlash);
                  if (secondSlash > firstSlash) {
                    char motor = requestHeader.charAt(firstSlash);
                    int spaceIndex = requestHeader.indexOf(' ', secondSlash + 1);
                    long steps = requestHeader.substring(secondSlash + 1, spaceIndex).toInt();
                    
                    if (!autoRunning) {
                      digitalWrite(ENABLE_PIN, LOW);
                      if (motor == 'Y') {
                        setSteeringSpeeds(1.0, 1.0);
                        stepperY.move(steps);
                      } else if (motor == 'Z') {
                        setSteeringSpeeds(1.0, 1.0);
                        stepperX.move(steps);
                      } else if (motor == 'F') {
                        if (imuPresent) { updateIMU(); targetHeadingDegrees = currentYawDegrees; imuHeadingLock = true; isManualJoggingStraight = true; }
                        setSteeringSpeeds(1.0, 1.0);
                        stepperY.move(steps);
                        stepperX.move(-steps);
                      } else if (motor == 'B') {
                        if (imuPresent) { updateIMU(); targetHeadingDegrees = currentYawDegrees; imuHeadingLock = true; isManualJoggingStraight = true; }
                        setSteeringSpeeds(1.0, 1.0);
                        stepperY.move(-steps);
                        stepperX.move(steps);
                      } else if (motor == 'L') {
                        // Check if Y and Z are currently moving
                        if (stepperY.distanceToGo() != 0 || stepperX.distanceToGo() != 0) {
                          // Steer Left: slow down Y for a few steps
                          long steerSteps = 800; // number of steps for steering nudge
                          long dir = (stepperY.distanceToGo() > 0) ? 1 : -1;
                          long distanceLeft = abs(stepperY.distanceToGo());
                          long actualSteerSteps = min(steerSteps, distanceLeft);
                          
                          if (actualSteerSteps > 50) {
                            steeringActive = true;
                            steeringMotor = 'Y';
                            steeringEndPos = stepperY.currentPosition() + (dir * actualSteerSteps);
                            stepperY.setMaxSpeed(config.maxSpeed * STEERING_INNER_FACTOR);
                            stepperY.setAcceleration(config.acceleration * STEERING_INNER_FACTOR);
                          }
                        } else {
                          // If not moving, start moving Forward but with Left steering applied from start
                          setSteeringSpeeds(STEERING_INNER_FACTOR, 1.0);
                          stepperY.move(steps * STEERING_INNER_FACTOR);
                          stepperX.move(-steps);
                          
                          steeringActive = true;
                          steeringMotor = 'Y';
                          steeringEndPos = stepperY.currentPosition() + min(800L, (long)(steps * STEERING_INNER_FACTOR));
                        }
                      } else if (motor == 'R') {
                        // Check if Y and Z are currently moving
                        if (stepperY.distanceToGo() != 0 || stepperX.distanceToGo() != 0) {
                          // Steer Right: slow down Z for a few steps
                          long steerSteps = 800; // number of steps for steering nudge
                          long dir = (stepperX.distanceToGo() > 0) ? 1 : -1;
                          long distanceLeft = abs(stepperX.distanceToGo());
                          long actualSteerSteps = min(steerSteps, distanceLeft);
                          
                          if (actualSteerSteps > 50) {
                            steeringActive = true;
                            steeringMotor = 'Z';
                            steeringEndPos = stepperX.currentPosition() + (dir * actualSteerSteps);
                            stepperX.setMaxSpeed(config.maxSpeed * STEERING_INNER_FACTOR);
                            stepperX.setAcceleration(config.acceleration * STEERING_INNER_FACTOR);
                          }
                        } else {
                          // If not moving, start moving Forward but with Right steering applied from start
                          setSteeringSpeeds(1.0, STEERING_INNER_FACTOR);
                          stepperY.move(steps);
                          stepperX.move(-steps * STEERING_INNER_FACTOR);
                          
                          steeringActive = true;
                          steeringMotor = 'Z';
                          steeringEndPos = stepperX.currentPosition() - min(800L, (long)(steps * STEERING_INNER_FACTOR));
                        }
                      } else if (motor == 'A') {
                        if (imuPresent) {
                          performing360Turn = true;
                          startIMUTurn(360.0, IDLE);
                        } else {
                          setSteeringSpeeds(0.5, 0.5);
                          stepperY.move(config.turnSteps90 * 4);
                          stepperX.move(config.turnSteps90 * 4);
                        }
                      } else if (motor == 'Q') {
                        if (imuPresent) {
                          startIMUTurn(-90.0, IDLE);
                        } else {
                          setSteeringSpeeds(0.5, 0.5);
                          stepperY.move(-config.turnSteps90);
                          stepperX.move(-config.turnSteps90);
                        }
                      } else if (motor == 'E') {
                        if (imuPresent) {
                          startIMUTurn(90.0, IDLE);
                        } else {
                          setSteeringSpeeds(0.5, 0.5);
                          stepperY.move(config.turnSteps90);
                          stepperX.move(config.turnSteps90);
                        }
                      } else if (motor == 'Z') {
                        if (imuPresent) {
                          startIMUTurn(-180.0, IDLE);
                        } else {
                          setSteeringSpeeds(0.5, 0.5);
                          stepperY.move(-config.turnSteps90 * 2);
                          stepperX.move(-config.turnSteps90 * 2);
                        }
                      } else if (motor == 'C') {
                        if (imuPresent) {
                          startIMUTurn(180.0, IDLE);
                        } else {
                          setSteeringSpeeds(0.5, 0.5);
                          stepperY.move(config.turnSteps90 * 2);
                          stepperX.move(config.turnSteps90 * 2);
                        }
                      }
                      client.println("HTTP/1.1 200 OK");
                      client.println("Content-Type: application/json");
                      client.println("Access-Control-Allow-Origin: *");
                      client.println("Connection: close");
                      client.println();
                      client.print("{\"status\":\"ok\",\"message\":\"Jogged ");
                      client.print(motor);
                      client.print(" by ");
                      client.print(steps);
                      client.println(" steps\"}");
                    } else {
                      client.println("HTTP/1.1 400 Bad Request");
                      client.println("Content-Type: application/json");
                      client.println("Access-Control-Allow-Origin: *");
                      client.println("Connection: close");
                      client.println();
                      client.println("{\"status\":\"error\",\"message\":\"Cannot jog while auto-running\"}");
                    }
                  } else {
                    client.println("HTTP/1.1 400 Bad Request");
                    client.println("Content-Type: application/json");
                    client.println("Access-Control-Allow-Origin: *");
                    client.println("Connection: close");
                    client.println();
                    client.println("{\"status\":\"error\",\"message\":\"Invalid jog path\"}");
                  }
                }
                else if (requestHeader.startsWith("POST /api/measure/area")) {
                  measureAreaActive = true;
                  measureStraightActive = false;
                  measuredLengthCm = 0.0;
                  measuredWidthCm = 0.0;
                  measureStartHeading = currentYawDegrees;
                  client.println("HTTP/1.1 200 OK");
                  client.println("Content-Type: application/json");
                  client.println("Access-Control-Allow-Origin: *");
                  client.println("Connection: close");
                  client.println();
                  client.println("{\"status\":\"ok\",\"message\":\"Area Measurement Started\"}");
                }
                else if (requestHeader.startsWith("POST /api/measure/straight")) {
                  measureStraightActive = true;
                  measureAreaActive = false;
                  measuredStraightCm = 0.0;
                  client.println("HTTP/1.1 200 OK");
                  client.println("Content-Type: application/json");
                  client.println("Access-Control-Allow-Origin: *");
                  client.println("Connection: close");
                  client.println();
                  client.println("{\"status\":\"ok\",\"message\":\"Straight Measurement Started\"}");
                }
                else if (requestHeader.startsWith("POST /api/reset")) {
                  autoRunning = false;
                  stepperY.stop();
                  stepperX.stop();
                  setSteeringSpeeds(1.0, 1.0);
                  robotState = IDLE;
                  isManualJoggingStraight = false;
                  imuHeadingLock = false;
                  performing360Turn = false;
                  accumulatedWidth = 0.0;
                  headLaps = 0;
                  digitalWrite(ENABLE_PIN, HIGH);

                  client.println("HTTP/1.1 200 OK");
                  client.println("Content-Type: application/json");
                  client.println("Access-Control-Allow-Origin: *");
                  client.println("Connection: close");
                  client.println();
                  client.println("{\"status\":\"ok\",\"message\":\"Process Reset\"}");
                }
                else if (requestHeader.startsWith("POST /api/unlock_yaw")) {
                  imuHeadingLock = false;
                  isManualJoggingStraight = false;
                  setSteeringSpeeds(1.0, 1.0); // Remove any PI speed limits
                  
                  client.println("HTTP/1.1 200 OK");
                  client.println("Content-Type: application/json");
                  client.println("Access-Control-Allow-Origin: *");
                  client.println("Connection: close");
                  client.println();
                  client.println("{\"status\":\"ok\",\"message\":\"Yaw Lock Released\"}");
                }
                // POST Operations
                else if (requestHeader.startsWith("POST /api/start")) {
                  autoRunning = true;
                  if (robotState == COMPLETED) accumulatedWidth = 0.0;
                  robotState = IDLE;
                  if (imuPresent) {
                    updateIMU();
                    absoluteStartHeading = currentYawDegrees;
                  }
                  client.println("HTTP/1.1 200 OK");
                  client.println("Content-Type: application/json");
                  client.println("Access-Control-Allow-Origin: *");
                  client.println("Connection: close");
                  client.println();
                  client.println("{\"status\":\"ok\",\"message\":\"Running\"}");
                }
                else if (requestHeader.startsWith("POST /api/stop")) {
                  autoRunning = false;
                  stepperY.stop();
                  stepperX.stop();
                  digitalWrite(ENABLE_PIN, HIGH);
                  client.println("HTTP/1.1 200 OK");
                  client.println("Content-Type: application/json");
                  client.println("Access-Control-Allow-Origin: *");
                  client.println("Connection: close");
                  client.println();
                  client.println("{\"status\":\"ok\",\"message\":\"Stopped\"}");
                }
                else if (requestHeader.startsWith("POST /api/reset_laps")) {
                  accumulatedWidth = 0.0;
                  client.println("HTTP/1.1 200 OK");
                  client.println("Content-Type: application/json");
                  client.println("Access-Control-Allow-Origin: *");
                  client.println("Connection: close");
                  client.println();
                  client.println("{\"status\":\"ok\",\"message\":\"Laps Reset\"}");
                }
                else if (requestHeader.startsWith("POST /api/reset")) {
                  client.println("HTTP/1.1 200 OK");
                  client.println("Content-Type: application/json");
                  client.println("Access-Control-Allow-Origin: *");
                  client.println("Connection: close");
                  client.println();
                  client.println("{\"status\":\"ok\",\"message\":\"Rebooting\"}");
                  client.flush();
                  delay(500);
                  NVIC_SystemReset();
                }
                else if (requestHeader.startsWith("POST /api/config")) {
                  String body = "";
                  if (contentLength > 0) {
                    unsigned long startWait = millis();
                    while (client.connected() && (client.available() < contentLength) && (millis() - startWait < 150)) {
                      delay(1);
                    }
                    while (client.available() && body.length() < contentLength) {
                      body += (char)client.read();
                    }
                  }
                  
                  float areaLength = -1;
                  float areaWidth = -1;
                  float strokeSize = -1;
                  float eSteps = -1;
                  long turnSteps90 = -1;
                  long stepsToMoveHead = -1;
                  float maxSpeed = -1;
                  float maxSpeedHead = -1;
                  int forceAP = -1;
                  
                  int idx = body.indexOf("\"areaLength\":");
                  if (idx >= 0) areaLength = body.substring(idx + 13, body.indexOf(',', idx)).toFloat();
                  
                  idx = body.indexOf("\"areaWidth\":");
                  if (idx >= 0) areaWidth = body.substring(idx + 12, body.indexOf(',', idx)).toFloat();

                  idx = body.indexOf("\"strokeSize\":");
                  if (idx >= 0) strokeSize = body.substring(idx + 13, body.indexOf(',', idx)).toFloat();

                  idx = body.indexOf("\"eSteps\":");
                  if (idx >= 0) eSteps = body.substring(idx + 9, body.indexOf(',', idx)).toFloat();

                  idx = body.indexOf("\"turnSteps90\":");
                  if (idx >= 0) turnSteps90 = body.substring(idx + 14, body.indexOf(',', idx)).toInt();

                  idx = body.indexOf("\"stepsToMoveHead\":");
                  if (idx >= 0) stepsToMoveHead = body.substring(idx + 18, body.indexOf(',', idx)).toInt();
                  
                  idx = body.indexOf("\"maxSpeed\":");
                  if (idx >= 0) maxSpeed = body.substring(idx + 11, body.indexOf(',', idx)).toFloat();
                  
                  idx = body.indexOf("\"maxSpeedHead\":");
                  if (idx >= 0) maxSpeedHead = body.substring(idx + 15, body.indexOf(',', idx)).toFloat();
                  
                  idx = body.indexOf("\"forceAP\":");
                  if (idx >= 0) {
                    int endIdx = body.indexOf(',', idx);
                    if (endIdx < 0) endIdx = body.indexOf('}', idx);
                    forceAP = body.substring(idx + 10, endIdx).toInt();
                  }
                  
                  if (areaLength > 0) config.areaLength = areaLength;
                  if (areaWidth > 0) config.areaWidth = areaWidth;
                  if (strokeSize > 0) config.strokeSize = strokeSize;
                  if (eSteps > 0) config.eSteps = eSteps;
                  if (turnSteps90 > 0) config.turnSteps90 = turnSteps90;
                  if (stepsToMoveHead > 0) config.stepsToMoveHead = stepsToMoveHead;
                  if (maxSpeed > 0) config.maxSpeed = maxSpeed;
                  if (maxSpeedHead > 0) config.maxSpeedHead = maxSpeedHead;
                  if (forceAP >= 0) config.forceAP = (forceAP == 1);
                  
                  saveConfig();
                  
                  client.println("HTTP/1.1 200 OK");
                  client.println("Content-Type: application/json");
                  client.println("Access-Control-Allow-Origin: *");
                  client.println("Connection: close");
                  client.println();
                  client.println("{\"status\":\"ok\",\"message\":\"Configuration applied successfully over Wi-Fi\"}");
                }
                // POST OTA firmware upload
                else if (requestHeader.startsWith("POST /api/update")) {
                  if (contentLength > 0) {
                    InternalStorage.close(); // Reset any previous unclosed OTA handle
                    if (InternalStorage.open(contentLength)) {
                      long bytesRead = 0;
                      const int bufSize = 512;
                      uint8_t buffer[bufSize];
                      
                      while (bytesRead < contentLength && client.connected()) {
                        int available = client.available();
                        if (available > 0) {
                          int toRead = min(available, bufSize);
                          if (bytesRead + toRead > contentLength) {
                            toRead = contentLength - bytesRead;
                          }
                          int readBytes = client.read(buffer, toRead);
                          if (readBytes > 0) {
                            for (int i = 0; i < readBytes; i++) {
                              InternalStorage.write(buffer[i]);
                            }
                            bytesRead += readBytes;
                          }
                        } else {
                          delay(1);
                        }
                      }
                      
                      InternalStorage.close();

                      if (bytesRead == contentLength) {
                        client.println("HTTP/1.1 200 OK");
                        client.println("Content-Type: application/json");
                        client.println("Access-Control-Allow-Origin: *");
                        client.println("Connection: close");
                        client.println();
                        client.println("{\"status\":\"success\",\"message\":\"Update success. Rebooting...\"}");
                        client.flush();
                        delay(1000);
                        InternalStorage.apply();
                      } else {
                        client.println("HTTP/1.1 400 Bad Request");
                        client.println("Content-Type: application/json");
                        client.println("Access-Control-Allow-Origin: *");
                        client.println("Connection: close");
                        client.println();
                        client.print("{\"status\":\"error\",\"message\":\"Incomplete file transfer.\"}");
                      }
                    } else {
                      client.println("HTTP/1.1 500 Internal Server Error");
                      client.println("Content-Type: application/json");
                      client.println("Access-Control-Allow-Origin: *");
                      client.println("Connection: close");
                      client.println();
                      client.println("{\"status\":\"error\",\"message\":\"Failed to open internal storage.\"}");
                    }
                  } else {
                    client.println("HTTP/1.1 400 Bad Request");
                    client.println("Content-Type: application/json");
                    client.println("Access-Control-Allow-Origin: *");
                    client.println("Connection: close");
                    client.println();
                    client.println("{\"status\":\"error\",\"message\":\"Missing Content-Length\"}");
                  }
                  break;
                }
                else {
                  // Serve mobile-friendly controller dashboard
                  client.println("HTTP/1.1 200 OK");
                  client.println("Content-Type: text/html");
                  client.println("Connection: close");
                  client.println();
                  client.print(INDEX_HTML);
                }
                break;
              } else {
                currentLine = "";
              }
            }
          }
        }
      }
    }
    delay(5);
    client.stop();
  }
}

// Generate JSON status packet representing telemetry values
void getStatusJson(char* buf, int maxLen) {
  int wifiStatus = currentWifiStatus; // Use cached status!
  char ipStr[16];
  if (wifiStatus == WL_CONNECTED || wifiStatus == WL_AP_LISTENING || wifiStatus == WL_AP_CONNECTED) {
    IPAddress ip = WiFi.localIP();
    sprintf(ipStr, "%d.%d.%d.%d", ip[0], ip[1], ip[2], ip[3]);
  } else {
    strcpy(ipStr, "0.0.0.0");
  }

  int rssi = (wifiStatus == WL_CONNECTED) ? WiFi.RSSI() : 0;
  
  const char* stateStr = "IDLE";
  if (autoRunning) {
    stateStr = "RUNNING";
  } else if (robotState == COMPLETED) {
    stateStr = "COMPLETED";
  }

  const char* currentSSID = (wifiStatus == WL_AP_LISTENING || wifiStatus == WL_AP_CONNECTED) ? AP_SSID : (has_wifi_config ? config.ssid : "");

  snprintf(buf, maxLen, 
    "{\"state\":\"%s\",\"accumulatedWidth\":%.2f,\"areaWidth\":%.2f,\"areaLength\":%.2f,\"strokeSize\":%.2f,\"eSteps\":%.2f,\"turnSteps90\":%ld,\"nozzlePos\":%ld,\"robotX\":%ld,\"robotY\":%ld,\"stepsToMoveHead\":%ld,\"maxSpeed\":%.1f,\"maxSpeedHead\":%.1f,\"wifi_status\":%d,\"ip_address\":\"%s\",\"ssid\":\"%s\",\"rssi\":%d,\"forceAP\":%d,\"imuPresent\":%d,\"yaw\":%.2f,\"measL\":%.2f,\"measW\":%.2f,\"measS\":%.2f,\"lockedHeading\":%.2f,\"isHeadingLocked\":%d}",
    stateStr, accumulatedWidth, config.areaWidth, config.areaLength, config.strokeSize, config.eSteps, config.turnSteps90, 0L, stepperY.currentPosition(), stepperX.currentPosition(),
    config.stepsToMoveHead, config.maxSpeed, config.maxSpeedHead, wifiStatus, ipStr, currentSSID, rssi, config.forceAP ? 1 : 0, imuPresent ? 1 : 0, currentYawDegrees,
    measuredLengthCm, measuredWidthCm, measuredStraightCm, targetHeadingDegrees, imuHeadingLock ? 1 : 0
  );
}

// Send JSON status over WiFi client connection
void sendJsonStatus(WiFiClient &client) {
  char buf[1024];
  getStatusJson(buf, sizeof(buf));
  client.println(buf);
}

// Print JSON status to USB Serial for local server bridging
void printJsonStatus() {
  char buf[1024];
  getStatusJson(buf, sizeof(buf));
  Serial.print("STATUS_JSON:");
  Serial.println(buf);
}

// Embed highly-optimized mobile responsive HTML controller dashboard directly into Flash program memory
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>AquaShield Control</title>
<style>
body{margin:0;font-family:system-ui,-apple-system,sans-serif;background:#0d1117;color:#c9d1d9;display:flex;flex-direction:column;align-items:center;padding:16px;box-sizing:border-box}
.card{background:rgba(255,255,255,0.03);backdrop-filter:blur(12px);-webkit-backdrop-filter:blur(12px);border:1px solid rgba(255,255,255,0.08);border-radius:16px;padding:16px;width:100%;max-width:360px;margin-bottom:16px;box-sizing:border-box;box-shadow:0 8px 32px 0 rgba(0,0,0,0.37)}
h2{margin:0 0 12px 0;font-size:1.1rem;text-align:center;color:#58a6ff;text-transform:uppercase;letter-spacing:1px}
.status-row{display:flex;justify-content:space-between;margin-bottom:8px;font-size:0.9rem}
.badge{padding:2px 8px;border-radius:12px;background:#21262d;font-weight:bold;color:#8b949e}
.badge.active{background:rgba(56,189,248,0.15);color:#38bdf8}
.progress-bar{height:10px;background:#21262d;border-radius:5px;overflow:hidden;margin:12px 0}
.progress-fill{height:100%;width:0%;background:#238636;transition:width 0.3s;box-shadow:0 0 8px #238636}
.btn-grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
button{background:#21262d;border:1px solid rgba(255,255,255,0.1);color:#c9d1d9;padding:12px;border-radius:8px;font-size:0.95rem;cursor:pointer;display:flex;align-items:center;justify-content:center;font-weight:bold;transition:all 0.1s}
button:active{background:#30363d;transform:scale(0.98)}
.btn-start{background:#238636;color:#fff;border-color:#2ea043}.btn-start:active{background:#2ea043}
.btn-stop{background:#da3637;color:#fff;border-color:#f85149}.btn-stop:active{background:#f85149}
.dpad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;max-width:240px;margin:16px auto}
.dpad button{height:60px;padding:0;font-size:1.4rem}
.dpad .center-btn{font-size:0.8rem;background:rgba(255,255,255,0.05);color:#58a6ff}
.step-cfg{display:flex;justify-content:space-between;align-items:center;margin-top:12px;font-size:0.9rem}
select{background:#21262d;color:#c9d1d9;border:1px solid rgba(255,255,255,0.1);padding:6px;border-radius:4px;outline:none}
</style>
</head>
<body>
<div class="card">
  <h2>AquaShield Status</h2>
  <div class="status-row">
    <span>State:</span><span id="state" class="badge">CONNECTING</span>
  </div>
  <div class="status-row">
    <span>Heading (Yaw):</span><span id="yaw-val" style="font-weight:bold; color:#38bdf8;">--&deg;</span>
  </div>
  <div class="status-row">
    <span>Locked Yaw:</span>
    <div style="display:flex; align-items:center; gap:8px;">
      <span id="locked-yaw-val" style="font-weight:bold; color:#8b949e;">OFF</span>
      <button onclick="sendCmd('/api/unlock_yaw')" style="padding:2px 8px; font-size:0.7rem; height:auto; min-height:0; background:rgba(255,255,255,0.1);">Release</button>
    </div>
  </div>
  <div class="status-row">
    <span>Area Covered:</span><span id="laps">0.0 / 0.0</span>
  </div>
  <div class="progress-bar"><div id="progress" class="progress-fill"></div></div>
  <canvas id="viz" width="280" height="140" style="width:100%;height:auto;border-radius:6px;background:#0d1117;border:1px solid rgba(255,255,255,0.1);margin-top:10px;"></canvas>
  <div class="btn-grid" style="grid-template-columns: 1fr 1fr 1fr; margin-top:8px;">
    <button onclick="sendCmd('/api/start')" class="btn-start">START</button>
    <button onclick="sendCmd('/api/stop')" class="btn-stop">STOP</button>
    <button onclick="sendCmd('/api/reset')" style="background:#e55757; color:#fff; border-color:#f77171;">RESET</button>
  </div>
</div>

<div class="card">
  <h2>Jog Control</h2>
  <div class="dpad">
    <button onclick="jog('Q')" class="center-btn" style="background:rgba(255,255,255,0.08);color:#c9d1d9;">90&deg;<br>LEFT</button>
    <button id="btn-up">&#9650;</button>
    <button onclick="jog('E')" class="center-btn" style="background:rgba(255,255,255,0.08);color:#c9d1d9;">90&deg;<br>RIGHT</button>
    <button id="btn-left">&#9664;</button>
    <button onclick="jog('A')" class="center-btn">TURN<br>360</button>
    <button id="btn-right">&#9654;</button>
    <button onclick="jog('Z')" class="center-btn" style="background:rgba(255,255,255,0.08);color:#c9d1d9;">180&deg;<br>LEFT</button>
    <button id="btn-down">&#9660;</button>
    <button onclick="jog('C')" class="center-btn" style="background:rgba(255,255,255,0.08);color:#c9d1d9;">180&deg;<br>RIGHT</button>
  </div>
  <div class="step-cfg">
    <span>Distance Travelled:</span>
    <span id="distanceTravelled" style="font-weight:bold; color:#58a6ff;">0.00 cm</span>
  </div>
</div>

<div class="card">
  <h2>Measurement Tools</h2>
  <div class="btn-grid" style="margin-bottom:12px;">
    <button onclick="sendCmd('/api/measure/area')" style="background:#0284c7; color:#fff; border-color:#38bdf8;">Meas Area (Btn A)</button>
    <button onclick="sendCmd('/api/measure/straight')" style="background:#059669; color:#fff; border-color:#34d399;">Meas Str (Btn B)</button>
  </div>
  <div class="step-cfg">
    <span>Meas Length:</span><span id="measL" style="font-weight:bold; color:#58a6ff;">0.00 cm</span>
  </div>
  <div class="step-cfg">
    <span>Meas Width:</span><span id="measW" style="font-weight:bold; color:#58a6ff;">0.00 cm</span>
  </div>
  <div class="step-cfg">
    <span>Meas Straight:</span><span id="measS" style="font-weight:bold; color:#34d399;">0.00 cm</span>
  </div>
</div>

<div class="card">
  <h2>Sequence Parameters</h2>
  <div class="step-cfg">
    <span>E-Steps (Steps/cm):</span>
    <input type="number" id="eSteps" value="100" style="width: 80px; background:#21262d; color:#c9d1d9; border:1px solid rgba(255,255,255,0.1); padding:6px; border-radius:4px; outline:none;" />
  </div>
  <div class="step-cfg">
    <span>Area Length (cm):</span>
    <input type="number" id="m-area-length" value="100" style="width:80px;background:#21262d;color:#c9d1d9;border:1px solid rgba(255,255,255,0.1);padding:6px;border-radius:4px;outline:none;" />
  </div>
  <div class="step-cfg">
    <span>Area Width (cm):</span>
    <input type="number" id="m-area-width" value="100" style="width:80px;background:#21262d;color:#c9d1d9;border:1px solid rgba(255,255,255,0.1);padding:6px;border-radius:4px;outline:none;" />
  </div>
  <div class="step-cfg">
    <span>Stroke Size (cm):</span>
    <input type="number" id="m-stroke-size" value="10" style="width:80px;background:#21262d;color:#c9d1d9;border:1px solid rgba(255,255,255,0.1);padding:6px;border-radius:4px;outline:none;" />
  </div>
  <div class="step-cfg">
    <span>Turn 90 Steps:</span>
    <input type="number" id="m-turn-steps" value="800" style="width:80px;background:#21262d;color:#c9d1d9;border:1px solid rgba(255,255,255,0.1);padding:6px;border-radius:4px;outline:none;" />
  </div>
  <div class="step-cfg">
    <span>Max Speed:</span>
    <input type="number" id="m-max-speed" value="1000" style="width:80px;background:#21262d;color:#c9d1d9;border:1px solid rgba(255,255,255,0.1);padding:6px;border-radius:4px;outline:none;" />
  </div>
  <div class="btn-grid" style="margin-top:12px;">
    <button onclick="saveCfg()" class="btn-start" style="grid-column: span 2;">Save Config</button>
  </div>
</div>

<script>

function saveCfg() {
  const payload = {
    areaLength: parseFloat(document.getElementById('m-area-length').value),
    areaWidth: parseFloat(document.getElementById('m-area-width').value),
    strokeSize: parseFloat(document.getElementById('m-stroke-size').value),
    turnSteps90: parseInt(document.getElementById('m-turn-steps').value),
    eSteps: parseFloat(document.getElementById('eSteps').value),
    maxSpeed: parseFloat(document.getElementById('m-max-speed').value)
  };
  fetch('/api/config', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(payload)
  }).then(r=>r.json()).then(d=>alert(d.message)).catch(e=>alert(e));
}

let isMovingF = false;
let isMovingB = false;
let startPos = null;
let currentY = 0;

function sendCmd(url) {
  fetch(url, {method:'POST'}).then(r=>r.json()).catch(e=>console.error(e));
}
function jog(dir, customSteps) {
  const steps = customSteps || 1000;
  sendCmd('/api/jog/' + dir + '/' + steps);
}
function steer(dir, active) {
  sendCmd('/api/steer/' + dir + '/' + active);
}

// Attach event listeners for hold-to-run (Up/Down) and hold-to-steer (Left/Right)
const btnUp = document.getElementById('btn-up');
const btnDown = document.getElementById('btn-down');
const btnLeft = document.getElementById('btn-left');
const btnRight = document.getElementById('btn-right');
const elESteps = document.getElementById('eSteps');

// Load E-Steps from local storage
const savedESteps = localStorage.getItem('eSteps');
if (savedESteps) elESteps.value = savedESteps;

// Save E-Steps on change
elESteps.addEventListener('input', (e) => {
  localStorage.setItem('eSteps', e.target.value);
});

// Forward (Up) - clickable switch (toggle)
btnUp.addEventListener('click', () => {
  if (isMovingF) {
    sendCmd('/api/stop');
    isMovingF = false;
  } else {
    jog('F', 1000000);
    isMovingF = true;
    isMovingB = false;
    startPos = currentY; // Set start position immediately
  }
});

// Backward (Down) - clickable switch (toggle)
btnDown.addEventListener('click', () => {
  if (isMovingB) {
    sendCmd('/api/stop');
    isMovingB = false;
  } else {
    jog('B', 1000000);
    isMovingB = true;
    isMovingF = false;
    startPos = currentY; // Set start position immediately
  }
});

// Left steer
btnLeft.addEventListener('mousedown', () => steer('L', 1));
btnLeft.addEventListener('touchstart', (e) => { e.preventDefault(); steer('L', 1); });
btnLeft.addEventListener('mouseup', () => steer('L', 0));
btnLeft.addEventListener('touchend', () => steer('L', 0));
btnLeft.addEventListener('mouseleave', () => steer('L', 0));

// Right steer
btnRight.addEventListener('mousedown', () => steer('R', 1));
btnRight.addEventListener('touchstart', (e) => { e.preventDefault(); steer('R', 1); });
btnRight.addEventListener('mouseup', () => steer('R', 0));
btnRight.addEventListener('touchend', () => steer('R', 0));
btnRight.addEventListener('mouseleave', () => steer('R', 0));

function updateStatus() {
  fetch('/api/status')
    .then(r=>r.json())
    .then(d=>{
      const badge = document.getElementById('state');
      badge.innerText = d.state;
      if(d.state !== 'IDLE') {
        badge.classList.add('active');
      } else {
        badge.classList.remove('active');
      }
      if(d.state === 'IDLE' || d.state === 'COMPLETED') {
        isMovingF = false;
        isMovingB = false;
      }
      if(d.yaw !== undefined) {
        document.getElementById('yaw-val').innerHTML = d.yaw.toFixed(1) + '&deg;';
      }
      if (d.isHeadingLocked !== undefined) {
        if (d.isHeadingLocked) {
          document.getElementById('locked-yaw-val').innerHTML = d.lockedHeading.toFixed(1) + '&deg;';
          document.getElementById('locked-yaw-val').style.color = '#34d399';
        } else {
          document.getElementById('locked-yaw-val').innerText = 'OFF';
          document.getElementById('locked-yaw-val').style.color = '#8b949e';
        }
      }
      document.getElementById('laps').innerText = (d.accumulatedWidth || 0).toFixed(1) + ' / ' + (d.areaWidth || 0).toFixed(1);
      const pct = d.areaWidth > 0 ? (d.accumulatedWidth / d.areaWidth) * 100 : 0;
      document.getElementById('progress').style.width = Math.min(Math.max(pct, 0), 100) + '%';
      if (d.robotY !== undefined) currentY = d.robotY;

      if (d.areaLength && document.activeElement !== document.getElementById('m-area-length')) document.getElementById('m-area-length').value = d.areaLength;
      if (d.areaWidth && document.activeElement !== document.getElementById('m-area-width')) document.getElementById('m-area-width').value = d.areaWidth;
      if (d.strokeSize && document.activeElement !== document.getElementById('m-stroke-size')) document.getElementById('m-stroke-size').value = d.strokeSize;
      if (d.turnSteps90 && document.activeElement !== document.getElementById('m-turn-steps')) document.getElementById('m-turn-steps').value = d.turnSteps90;
      if (d.eSteps && document.activeElement !== document.getElementById('eSteps')) document.getElementById('eSteps').value = d.eSteps;
      if (d.maxSpeed && document.activeElement !== document.getElementById('m-max-speed')) document.getElementById('m-max-speed').value = d.maxSpeed;

      
      if (startPos !== null && d.robotY !== undefined) {
          const eSteps = parseFloat(document.getElementById('eSteps').value) || 100;
          const travelledSteps = Math.abs(d.robotY - startPos);
          const travelledCm = travelledSteps / eSteps;
          document.getElementById('distanceTravelled').innerText = travelledCm.toFixed(2) + ' cm';
      }

      function fmtDist(cm) {
        if (Math.abs(cm) >= 1000) return (cm/100).toFixed(2) + ' m';
        return cm.toFixed(2) + ' cm';
      }
      if (d.measL !== undefined) document.getElementById('measL').innerText = fmtDist(d.measL);
      if (d.measW !== undefined) document.getElementById('measW').innerText = fmtDist(d.measW);
      if (d.measS !== undefined) document.getElementById('measS').innerText = fmtDist(d.measS);

      drawVisualizer(d);
    })
    .catch(e=>{
      document.getElementById('state').innerText = 'OFFLINE';
      document.getElementById('state').classList.remove('active');
    });
}

function drawVisualizer(d) {
  const canvas = document.getElementById('viz');
  if(!canvas) return;
  const ctx = canvas.getContext('2d');
  const w = canvas.width, h = canvas.height;
  ctx.clearRect(0,0,w,h);

  const pad = 10;
  const drawW = w - pad*2, drawH = h - pad*2;
  const areaW = Math.max(d.areaWidth || 100, 1);
  const areaL = Math.max(d.areaLength || 100, 1);
  const strokeS = Math.max(d.strokeSize || 10, 1);

  ctx.strokeStyle = 'rgba(255,255,255,0.2)';
  ctx.lineWidth = 1;
  ctx.strokeRect(pad, pad, drawW, drawH);

  const totalStrokes = Math.max(Math.ceil(areaW / strokeS), 1);
  const strokePxW = (strokeS / areaW) * drawW;
  const currentAcc = Math.min(d.accumulatedWidth || 0, areaW);
  const completedStrokes = Math.floor(currentAcc / strokeS);

  for(let i=0; i<totalStrokes; i++) {
    const sx = pad + i*strokePxW;
    const isDone = (i < completedStrokes);
    const isCurrent = (i === completedStrokes);
    if(isDone) {
      ctx.fillStyle = 'rgba(46, 160, 67, 0.4)';
      ctx.fillRect(sx, pad, Math.min(strokePxW, pad+drawW-sx), drawH);
    } else if(isCurrent && d.state === 'RUNNING') {
      ctx.fillStyle = 'rgba(88, 166, 255, 0.3)';
      ctx.fillRect(sx, pad, Math.min(strokePxW, pad+drawW-sx), drawH);
    }
    ctx.strokeStyle = 'rgba(255,255,255,0.08)';
    ctx.strokeRect(sx, pad, Math.min(strokePxW, pad+drawW-sx), drawH);
  }

  // Draw dashed lawnmower path line
  ctx.beginPath();
  ctx.strokeStyle = 'rgba(88, 166, 255, 0.4)';
  ctx.setLineDash([3,3]);
  for(let i=0; i<totalStrokes; i++) {
    const cx = pad + (i + 0.5)*strokePxW;
    if(cx > pad + drawW) break;
    if(i % 2 === 0) {
      ctx.moveTo(cx, pad); ctx.lineTo(cx, pad + drawH);
    } else {
      ctx.moveTo(cx, pad + drawH); ctx.lineTo(cx, pad);
    }
  }
  ctx.stroke();
  ctx.setLineDash([]);

  // Rover Marker
  const curX = Math.min(pad + (completedStrokes + 0.5)*strokePxW, pad + drawW);
  const eSteps = parseFloat(document.getElementById('eSteps')?.value || 100);
  let curYCm = 0;
  if(startPos !== null && d.robotY !== undefined) {
    curYCm = Math.abs(d.robotY - startPos) / eSteps;
  }
  const yRatio = Math.min(Math.max(curYCm / areaL, 0), 1);
  const curYPx = (completedStrokes % 2 === 0) ? (pad + yRatio*drawH) : (pad + (1 - yRatio)*drawH);

  ctx.fillStyle = '#58a6ff';
  ctx.shadowColor = '#58a6ff';
  ctx.shadowBlur = 8;
  ctx.beginPath();
  ctx.arc(curX, curYPx, 5, 0, Math.PI*2);
  ctx.fill();
  ctx.shadowBlur = 0;
}

setInterval(updateStatus, 1000);
updateStatus();
</script>
</body>
</html>
)rawliteral";
