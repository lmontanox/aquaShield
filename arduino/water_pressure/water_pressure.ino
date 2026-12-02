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
#define MOTORZ_PIN_STEP 4
#define MOTORZ_PIN_DIR 7
#define ENABLE_PIN 8 // CNC Shield Enable (Active LOW)
#define STEERING_INNER_FACTOR 0.25 // Inner wheel speed/step factor for smooth pivot/curve turns (25%)
#define SWEEPER_STEPS_PER_CM 200.0f // 1/4-Step (800 steps/rev) + GT2 20T pulley (4cm/rev) = 200 steps/cm (30cm = 6000 steps)

// BNO085 IMU Definition & Physical Geometry (UART RVC Mode via Serial1)
#define BNO08X_RESET -1
Adafruit_BNO08x_RVC rvc;
BNO08x_RVC_Data heading;
bool imuPresent = false;

// Geometric Offset: IMU is ~230 cm behind the main drive roller axis.
// NOTE: Yaw is an angular orientation — the same for the whole rigid body regardless
// of where the IMU is mounted. This offset is relevant for lateral position estimation only.
const float IMU_REAR_OFFSET_CM = 230.0;

// Two-phase IMU turn speeds and thresholds (independent of sequence maxSpeed):
// Phase 1 (far from target): Fast approach (1600 steps/s)
// Phase 2 (close to target): Slow creep (480 steps/s — stops cleanly at the exact heading)
const float TURN_FAST_SPEED_SPS  = 1600.0f; // Independent fast-phase turn speed (steps/s)
const float TURN_CREEP_SPEED_SPS = 480.0f;  // Independent final creep turn speed (steps/s)
const float TURN_ACCEL_SPS2      = 2000.0f; // Independent turn acceleration (steps/s^2)
const float TURN_PHASE2_DEG      = 15.0f;   // Enter creep phase when within 15° of target
const float TURN_DONE_DEG        = 0.8f;    // Accept turn as complete within ±0.8° (instant stop from creep speed)

// Robot physical geometry
// Axle width = distance between the two drive wheel contact points (cm)
const float AXLE_WIDTH_CM = 280.0f;

// IMU Heading and Locked-Yaw Single-Side Stop Tracking Variables
float currentYawDegrees = 0.0;
float targetHeadingDegrees = 0.0;
float absoluteStartHeading = 0.0; // Captures the exact initial angle when START is sent
bool imuHeadingLock = false;
bool isManualJoggingStraight = false;

// State Machine Variables (volatile because they are accessed in ISR / main loop)
enum RobotState { IDLE, M_FWD_1, TURN_R_1, M_STRK_1, TURN_R_2, M_ALIGN_1, M_FWD_2, TURN_L_1, M_STRK_2, TURN_L_2, M_ALIGN_2, COMPLETED, IMU_TURN };
volatile RobotState robotState = IDLE;
volatile bool autoRunning = false;

// Single-side stop yaw aiming thresholds (with hysteresis to prevent chatter)
const float YAW_LOCK_TOLERANCE_DEG = 0.8f; // Stop the inner wheel if heading drifts beyond ±0.8°
const float YAW_LOCK_RELEASE_DEG   = 0.3f; // Release stopped wheel once heading is within ±0.3°
volatile bool yawStopY = false;            // Pauses Left wheel (Y) in ISR when steering Left
volatile bool yawStopX = false;            // Pauses Right wheel (X) in ISR when steering Right
long targetPassSteps = 0;                  // Exact rover-center steps to travel on the current straight pass
long passStartY = 0;                       // Stepper Y position at start of current straight pass
long passStartX = 0;                       // Stepper X position at start of current straight pass
bool yawEndAlignmentActive = false;        // Holds end-of-line completion until locked Yaw is achieved
unsigned long yawEndAlignStartTime = 0;    // Safety timeout timer for end-of-line yaw alignment
bool movingBackwardStraight = false;       // Tracks direction for straight-line yaw lock
unsigned long lastPidTime = 0;

// Function to normalize angle differences to [-180, +180] degrees
float normalizeAngleDeg(float angle) {
  while (angle > 180.0) angle -= 360.0;
  while (angle < -180.0) angle += 360.0;
  return angle;
}

// Fast 100Hz helper to update single-side motor pause flags immediately when new IMU yaw arrives
void updateYawLockStopFlags() {
  if (!imuPresent || !imuHeadingLock || (!autoRunning && !isManualJoggingStraight) || robotState == IMU_TURN) {
    yawStopY = false;
    yawStopX = false;
    return;
  }

  float err = normalizeAngleDeg(currentYawDegrees - targetHeadingDegrees);
  float absErr = abs(err);

  if (!yawStopY && !yawStopX) {
    // Currently driving both wheels: check if we drifted outside tolerance
    if (absErr > YAW_LOCK_TOLERANCE_DEG) {
      // Forward: err > 0 (drifted right/CW) -> stop Left wheel (Y) so Right wheel (X) pushes nose Left
      // Forward: err < 0 (drifted left/CCW) -> stop Right wheel (X) so Left wheel (Y) pushes nose Right
      bool stopLeft = movingBackwardStraight ? (err < 0.0f) : (err > 0.0f);
      yawStopY = stopLeft;
      yawStopX = !stopLeft;
    }
  } else {
    // Currently pausing one wheel to re-steer: release as soon as we reach the target band
    if (absErr <= YAW_LOCK_RELEASE_DEG) {
      yawStopY = false;
      yawStopX = false;
    } else if (absErr > YAW_LOCK_TOLERANCE_DEG) {
      // Ensure the correct side is stopped if we crossed through zero
      bool stopLeft = movingBackwardStraight ? (err < 0.0f) : (err > 0.0f);
      yawStopY = stopLeft;
      yawStopX = !stopLeft;
    }
  }
}

// IMU debug heartbeat variables
unsigned long lastImuDebugTime = 0;
unsigned long imuEventCount = 0;

// Function to update IMU sensor reading - called every loop() and during Wi-Fi waits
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

  if (got) {
    updateYawLockStopFlags();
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

  // Cleaning pattern & front-nozzle offset (added in RBT8/RBT9)
  uint8_t cleaningPattern; // 0 = U-Turn (180°), 1 = Fwd/Rev (0°, left-side hose)
  float nozzleOffsetCm;    // Distance from track pivot center to front nozzle (cm)
  float reverseFactor;     // Reverse step multiplier to match forward distance (e.g. 92/81 = 1.14)
};

RobotConfig config;
bool has_wifi_config = false;
unsigned long last_status_time = 0;
const unsigned long status_interval = 500; // print status every 500ms for responsiveness

// Create AccelStepper instances
AccelStepper stepperY(AccelStepper::DRIVER, MOTORY_PIN_STEP, MOTORY_PIN_DIR);
AccelStepper stepperX(AccelStepper::DRIVER, MOTORX_PIN_STEP, MOTORX_PIN_DIR);
AccelStepper stepperZ(AccelStepper::DRIVER, MOTORZ_PIN_STEP, MOTORZ_PIN_DIR);

// State Machine Tracking Variables
volatile float accumulatedWidth = 0.0;
volatile int headLaps = 0; // Keeping headLaps to avoid breaking other references just in case
volatile long targetZPosition = 0;

// Bumper Sweeper (Z Axis) State Variables (Point A = 0, Point B = config.stepsToMoveHead)
volatile bool sweeperRunning = false;
volatile bool sweeperMovingToB = true;
volatile uint32_t sweeperPauseTicks = 0;
const uint32_t SWEEPER_TURNAROUND_TICKS = 400; // 50ms pause at 8,000 Hz ISR rate

// IMU Closed-Loop Turning state tracking
float imuTurnTargetHeading = 0.0;
float imu360StartHeading = 0.0;   // Records yaw at the start of a 360° turn
RobotState nextStateAfterTurn = IDLE;
bool performing360Turn = false;
bool imu360PassedHalfway = false;
bool imuTurnInCreepPhase = false;
unsigned long imuTurnStartTime = 0;
unsigned long imuTurnCreepStartTime = 0;
const unsigned long IMU_TURN_CREEP_TIMEOUT_MS = 4000;  // Accept slightly wider tolerance if oscillating in creep > 4s
const unsigned long IMU_TURN_HARD_TIMEOUT_MS  = 15000; // Hard safety timeout so a 90°/180° turn can never hang forever
const float TURN_CREEP_TIMEOUT_DEG = 3.0f;             // Fallback acceptance window after creep timeout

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
void processSweeper();
void startSweeper();
void stopSweeper();
void setupTimer();
void setTurnSpeed(float turnSpeedSps);
void checkSteeringNudge();
void processIMUHeadingCorrection();
void startIMUTurn(float deltaAngleDeg, RobotState nextState);

// Hardware timer callback: executes 8,000 times per second in the background
void timer_callback(timer_callback_args_t *p_args) {
  // Execute step pulse calculations for Y and X locomotion motors
  // Pauses the side that needs adjustment when manual steerStop or IMU yawStop is active
  if (!steerStopY && !yawStopY) stepperY.run();
  if (!steerStopX && !yawStopX) stepperX.run();

  // Auto-pause Z sweeper during turns, lateral strokes, and alignment backups
  // Sweep when idle/manual-jogging OR during main cleaning passes (M_FWD_1, M_FWD_2)
  bool sweeperAllowed = sweeperRunning && (!autoRunning || robotState == M_FWD_1 || robotState == M_FWD_2) && (robotState != IMU_TURN);
  if (sweeperAllowed) {
    // Option 3: Constant-speed stepping in ISR (zero per-step floating-point acceleration math)
    stepperZ.runSpeedToPosition();

    // Handle Z-axis bumper sweeper turnaround directly in the hardware ISR
    // so Wi-Fi/HTTP delays in loop() can never stall or delay direction reversal
    if (stepperZ.distanceToGo() == 0) {
      if (sweeperPauseTicks < SWEEPER_TURNAROUND_TICKS) {
        sweeperPauseTicks++;
      } else {
        sweeperPauseTicks = 0;
        if (sweeperMovingToB) {
          sweeperMovingToB = false;
          stepperZ.moveTo(0);
          stepperZ.setSpeed(-config.maxSpeedHead);
        } else {
          sweeperMovingToB = true;
          stepperZ.moveTo(config.stepsToMoveHead);
          stepperZ.setSpeed(config.maxSpeedHead);
        }
      }
    }
  }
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
  pinMode(MOTORZ_PIN_STEP, OUTPUT);
  pinMode(MOTORZ_PIN_DIR, OUTPUT);

  // Initialize BNO085 in UART RVC mode on Serial1 (Pin 0 = RX, Pin 1 = TX)
  // The BNO085 must be wired in RVC/Vacuum mode: PS1=HIGH, PS0=LOW, UART TX -> Arduino Pin 0 (RX)
  performIMUProbe();

  if (!imuPresent) {
    Serial.println("IMU WARNING: BNO085 not detected. Operating in open-loop mode.");
  }

  // Read config from EEPROM and migrate if needed
  readConfig();

  // Apply motor configurations (2us pulse width reduces ISR execution time)
  stepperY.setMinPulseWidth(2);
  stepperX.setMinPulseWidth(2);
  stepperZ.setMinPulseWidth(2);
  applyMotorSettings();

  // Reset positions
  stepperY.setCurrentPosition(0);
  stepperX.setCurrentPosition(0);
  stepperZ.setCurrentPosition(0);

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

void processIMUHeadingCorrection() {
  if (!imuPresent) return;

  // 1. Update IMU readings (also updates yawStopY / yawStopX at 100Hz)
  updateIMU();

  // 2. Closed-Loop IMU Turning Check
  if (robotState == IMU_TURN) {
    yawStopY = false;
    yawStopX = false;
    float diff    = normalizeAngleDeg(currentYawDegrees - imuTurnTargetHeading);
    float absDiff = abs(diff);

    // ---- Helper: dynamically adjust turn speed ONLY when transitioning phases ----
    // Phase 1 (far away): fast approach  →  Phase 2 (close): slow creep
    // Uses independent turn speeds (steps/s) so lowering sequence maxSpeed never slows down 90° turns
    if (!performing360Turn) {
      bool shouldCreep = (absDiff <= TURN_PHASE2_DEG);
      if (shouldCreep && imuTurnCreepStartTime == 0) {
        imuTurnCreepStartTime = millis();
      }
      if (shouldCreep != imuTurnInCreepPhase) {
        imuTurnInCreepPhase = shouldCreep;
        if (shouldCreep) {
          setTurnSpeed(TURN_CREEP_SPEED_SPS); // Slow creep (480 steps/s)
        } else {
          setTurnSpeed(TURN_FAST_SPEED_SPS);  // Fast approach (1600 steps/s)
        }
      }
    }

    if (performing360Turn) {
      // For a 360° turn: require passing the halfway mark before accepting arrival.
      float traveledSoFar = normalizeAngleDeg(currentYawDegrees - imu360StartHeading);
      if (!imu360PassedHalfway && abs(traveledSoFar) >= 90.0) {
        imu360PassedHalfway = true;
      }
      if (imu360PassedHalfway && absDiff <= TURN_DONE_DEG) {
        imu360PassedHalfway = false;
        noInterrupts();
        stepperY.setCurrentPosition(stepperY.currentPosition());
        stepperX.setCurrentPosition(stepperX.currentPosition());
        interrupts();
        setSteeringSpeeds(1.0, 1.0);
        performing360Turn = false;
        imuTurnInCreepPhase = false;
        robotState = IDLE;
        autoRunning = false;
        if (!sweeperRunning) digitalWrite(ENABLE_PIN, HIGH);
        Serial.println("IMU TURN: 360-degree rotation complete. System returned to IDLE.");
      }
    } else {
      unsigned long now = millis();
      bool creepTimedOut = (imuTurnCreepStartTime != 0) &&
                           (now - imuTurnCreepStartTime > IMU_TURN_CREEP_TIMEOUT_MS) &&
                           (absDiff <= TURN_CREEP_TIMEOUT_DEG);
      bool hardTimedOut  = (imuTurnStartTime != 0) &&
                           (now - imuTurnStartTime > IMU_TURN_HARD_TIMEOUT_MS);

      if (absDiff <= TURN_DONE_DEG || creepTimedOut || hardTimedOut) {
        // Instant halt from creep speed: setCurrentPosition zeroes _speed, _stepInterval, and distanceToGo()
        noInterrupts();
        stepperY.setCurrentPosition(stepperY.currentPosition());
        stepperX.setCurrentPosition(stepperX.currentPosition());
        interrupts();
        setSteeringSpeeds(1.0, 1.0);
        imuTurnInCreepPhase = false;
        // Note: targetHeadingDegrees is already aligned with the exact absolute cardinal grid
        robotState = nextStateAfterTurn;
        imuHeadingLock = false; // Keep lock off until processRobotState sets the straight move
        if (hardTimedOut || creepTimedOut) {
          Serial.print("IMU TURN: Safety timeout accepted! heading="); Serial.print(currentYawDegrees);
          Serial.print("° (target="); Serial.print(imuTurnTargetHeading);
          Serial.print("°, error="); Serial.print(diff); Serial.println("°)");
        } else {
          Serial.print("IMU TURN: Complete! heading="); Serial.print(currentYawDegrees);
          Serial.print("° (target="); Serial.print(imuTurnTargetHeading);
          Serial.print("°, error="); Serial.print(diff); Serial.println("°)");
        }
      } else {
        // Ensure both wheels always turn toward imuTurnTargetHeading even if we slightly overshot
        long desiredDir = (diff < 0.0f) ? 1 : -1;
        noInterrupts();
        long remTurnY = stepperY.distanceToGo();
        long remTurnX = stepperX.distanceToGo();
        if ((desiredDir > 0 && (remTurnY <= 0 || remTurnX <= 0)) ||
            (desiredDir < 0 && (remTurnY >= 0 || remTurnX >= 0))) {
          stepperY.setCurrentPosition(stepperY.currentPosition());
          stepperX.setCurrentPosition(stepperX.currentPosition());
          stepperY.move(desiredDir * 50000L);
          stepperX.move(desiredDir * 50000L);
        }
        interrupts();
      }
    }
    return;
  }

  // 3. Straight-Line Single-Side Stop Yaw Aiming + True Center-Odometry Distance Control
  if (imuHeadingLock && (autoRunning || isManualJoggingStraight)) {
    updateYawLockStopFlags();

    noInterrupts();
    long posY = stepperY.currentPosition();
    long posX = stepperX.currentPosition();
    long tgtY = stepperY.targetPosition();
    long tgtX = stepperX.targetPosition();
    long remY = stepperY.distanceToGo();
    long remX = stepperX.distanceToGo();
    interrupts();

    int dirSign = movingBackwardStraight ? -1 : 1; // Forward: Y is +1, X is -1
    long dY = posY - passStartY;
    long dX = posX - passStartX;
    // Exact differential-drive center travel: both wheels = +1.0 step, single wheel paused = +0.5 step
    long centerSteps = (dirSign * (dY - dX)) / 2;
    long remainingCenter = targetPassSteps - centerSteps;

    // A) Continuously synchronize both stepper targets to the exact remaining rover-center distance:
    // - Straight driving: targets stay constant (zero AccelStepper disturbance, smooth accel/decel ramp).
    // - Single-wheel yaw steering: extends the running wheel by +0.5 step/step and pulls in the paused wheel
    //   by -0.5 step/step so Forward and Reverse always travel the exact same physical length.
    if (!yawEndAlignmentActive && targetPassSteps > 0 && remainingCenter > 0) {
      long newTargetY = posY + (dirSign * remainingCenter);
      long newTargetX = posX - (dirSign * remainingCenter);
      bool needSync = (abs(newTargetY - tgtY) >= 10) || (abs(newTargetX - tgtX) >= 10) ||
                      (remainingCenter <= 100 && (newTargetY != tgtY || newTargetX != tgtX)) ||
                      (remY == 0) || (remX == 0);
      if (needSync) {
        noInterrupts();
        stepperY.moveTo(newTargetY);
        stepperX.moveTo(newTargetX);
        interrupts();
      }
    }

    // B) Once exact center distance is reached, verify locked Yaw before completing the pass:
    bool passReached = (targetPassSteps > 0) ? (remainingCenter <= 0) : (remY == 0 && remX == 0);
    if (passReached || yawEndAlignmentActive) {
      float err = normalizeAngleDeg(currentYawDegrees - targetHeadingDegrees);
      float absErr = abs(err);

      if (!yawEndAlignmentActive && absErr > YAW_LOCK_TOLERANCE_DEG) {
        yawEndAlignmentActive = true;
        yawEndAlignStartTime = millis();
        noInterrupts();
        stepperY.setCurrentPosition(stepperY.currentPosition());
        stepperX.setCurrentPosition(stepperX.currentPosition());
        interrupts();
        setTurnSpeed(TURN_CREEP_SPEED_SPS); // Use gentle 480 steps/s creep so end-alignment never overshoots
      }

      bool timedOut = yawEndAlignmentActive && (millis() - yawEndAlignStartTime > 2000);

      if (yawEndAlignmentActive && absErr > YAW_LOCK_TOLERANCE_DEG && !timedOut) {
        // Still off target yaw at the end of the line -> gently step the outer wheel only!
        bool stopLeft = movingBackwardStraight ? (err < 0.0f) : (err > 0.0f);
        yawStopY = stopLeft;
        yawStopX = !stopLeft;

        noInterrupts();
        if (stopLeft) {
          // Left wheel (Y) stopped, feed corrective steps to Right wheel (X)
          if (abs(stepperX.distanceToGo()) < 100) {
            stepperX.move(-dirSign * 400);
          }
        } else {
          // Right wheel (X) stopped, feed corrective steps to Left wheel (Y)
          if (abs(stepperY.distanceToGo()) < 100) {
            stepperY.move(dirSign * 400);
          }
        }
        interrupts();
      } else {
        // Target yaw achieved (or 2s safety timeout reached) at the end of the line!
        // Stop both wheels cleanly and release imuHeadingLock so processRobotState() advances.
        noInterrupts();
        yawStopY = false;
        yawStopX = false;
        stepperY.setCurrentPosition(stepperY.currentPosition());
        stepperX.setCurrentPosition(stepperX.currentPosition());
        interrupts();
        setSteeringSpeeds(1.0, 1.0);
        yawEndAlignmentActive = false;
        imuHeadingLock = false;
        targetPassSteps = 0;
        isManualJoggingStraight = false;
        if (timedOut) {
          Serial.print("YAW LOCK: End-of-line alignment timed out at yaw=");
          Serial.print(currentYawDegrees);
          Serial.println(" deg (continuing sequence).");
        } else {
          Serial.print("YAW LOCK: Line completed on target yaw (");
          Serial.print(currentYawDegrees);
          Serial.println(" deg).");
        }
      }
    }
  }
}

void startIMUTurn(float deltaAngleDeg, RobotState nextState) {
  yawStopY = false;
  yawStopX = false;
  steerStopY = false;
  steerStopX = false;
  steeringActive = false;
  targetPassSteps = 0;
  yawEndAlignmentActive = false;
  imu360PassedHalfway = false;
  // Auto-sequence turns always have a non-IDLE nextState; ensure stale 360° flag can never hijack them
  if (nextState != IDLE) {
    performing360Turn = false;
  }
  if (imuPresent) {
    updateIMU();
    imuHeadingLock = false;
    imuTurnInCreepPhase = false;
    imuTurnStartTime = millis();
    imuTurnCreepStartTime = 0;
    imu360StartHeading = currentYawDegrees; // Always record where we started
    // In auto-cleaning sequence, always target the exact cardinal grid relative to absoluteStartHeading
    // (0°, +90°, +180°, +90°, 0°) so small errors never accumulate across turns!
    if (nextState == TURN_R_1 || nextState == TURN_L_1) {
      imuTurnTargetHeading = normalizeAngleDeg(absoluteStartHeading + 90.0f);
    } else if (nextState == TURN_R_2) {
      imuTurnTargetHeading = normalizeAngleDeg(absoluteStartHeading + (config.cleaningPattern == 1 ? 0.0f : 180.0f));
    } else if (nextState == TURN_L_2) {
      imuTurnTargetHeading = normalizeAngleDeg(absoluteStartHeading);
    } else {
      // Manual jog turn (90°, 180°, 360°)
      imuTurnTargetHeading = normalizeAngleDeg(currentYawDegrees + deltaAngleDeg);
    }
    targetHeadingDegrees = imuTurnTargetHeading;
    nextStateAfterTurn = nextState;
    robotState = IMU_TURN;
    
    // Start turn at independent fast phase speed; processIMUHeadingCorrection() will switch to
    // creep speed automatically once within TURN_PHASE2_DEG of the target.
    setTurnSpeed(TURN_FAST_SPEED_SPS);
    long turnDirection = (deltaAngleDeg > 0) ? 1 : -1;
    long maxTurnSteps = 50000; // Safe upper bound for steps while monitoring IMU heading
    noInterrupts();
    stepperY.move(turnDirection * maxTurnSteps);
    stepperX.move(turnDirection * maxTurnSteps);
    interrupts();
    
    Serial.print("IMU TURN: Starting turn of "); Serial.print(deltaAngleDeg);
    Serial.print(" deg. Start heading="); Serial.print(imu360StartHeading);
    Serial.print(" Target heading="); Serial.println(imuTurnTargetHeading);
  } else {
    // Open loop fallback using step counts if IMU is not present
    setTurnSpeed(TURN_FAST_SPEED_SPS);
    long steps = (deltaAngleDeg / 90.0) * config.turnSteps90;
    noInterrupts();
    stepperY.move(steps);
    stepperX.move(steps);
    interrupts();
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

  // 1d. Process bumper sweeper (Point A <-> Point B loop)
  processSweeper();

  // 1e. Check and process active steering nudges
  checkSteeringNudge();

  // 1f. Update measurements
  processMeasurements();

  unsigned long now = millis();
  bool anyMotorBusy = autoRunning || sweeperRunning || (stepperY.distanceToGo() != 0) || (stepperX.distanceToGo() != 0);

  // 2. Query WiFi status periodically only when all motors are idle
  if (!anyMotorBusy && (now - last_wifi_status_check >= 5000)) {
    currentWifiStatus = WiFi.status();
    last_wifi_status_check = now;
  }

  // 3. Handle serial interface (paced at 10ms intervals)
  if (now - last_serial_check >= 10) {
    handleSerialCommands();
    last_serial_check = now;
  }

  // 4. Handle Wi-Fi HTTP requests (defer during brief final IMU_TURN creep phase so 50-95ms HTTP waits never cause turn overshoot)
  bool turnCreeping = (robotState == IMU_TURN && imuTurnInCreepPhase);
  if (!turnCreeping && (currentWifiStatus == WL_CONNECTED || currentWifiStatus == WL_AP_LISTENING || currentWifiStatus == WL_AP_CONNECTED || currentWifiStatus == 7 || currentWifiStatus == 8)) {
    unsigned long check_interval = anyMotorBusy ? 200 : 50;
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
    // Set frequency to 8,000 Hz (checks/steps every 125 microseconds)
    // Lowered from 15kHz so 3 concurrent motors never starve Serial1 (BNO085 IMU) or ESP32-S3 (Wi-Fi)
    bool ok = stepperTimer.begin(TIMER_MODE_PERIODIC, timer_type, channel, 8000.0, 0.0, timer_callback);
    if (ok) {
      stepperTimer.setup_overflow_irq();
      stepperTimer.open();
      stepperTimer.start();
      Serial.println("SYSTEM: Hardware timer interrupt started successfully at 8kHz.");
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
  
  // 1. Check for current version format "RBT9" (dual pattern + nozzle offset + reverseFactor)
  if (strcmp(config.magic, "RBT9") == 0) {
    has_wifi_config = (config.ssid[0] != '\0');
    config.ssid[32] = '\0';
    config.password[64] = '\0';
  }
  // 2. Migrate RBT8 or older RBT versions to "RBT9" while preserving Wi-Fi & motor settings
  else if (strncmp(config.magic, "RBT", 3) == 0) {
    has_wifi_config = (config.ssid[0] != '\0');
    config.ssid[32] = '\0';
    config.password[64] = '\0';
    if (strcmp(config.magic, "RBT8") != 0) {
      if (strcmp(config.magic, "RBT7") != 0) {
        if (strcmp(config.magic, "RBT2") == 0) config.forceAP = false;
        config.stepsToMoveHead = 6000;
        config.maxSpeedHead = 2400.0;
        config.accelerationHead = 4000.0;
      }
      config.cleaningPattern = 0;
      config.nozzleOffsetCm = 28.5f;
    }
    config.reverseFactor = 1.14f;
    strcpy(config.magic, "RBT9");
    EEPROM.put(0, config);
    Serial.println("EEPROM MIGRATE: Migrated to RBT9.");
  }
  // 3. Check for old water pressure structure "WIFI" and auto-migrate credentials
  else if (strcmp(config.magic, "WIFI") == 0) {
    has_wifi_config = (config.ssid[0] != '\0');
    config.ssid[32] = '\0';
    config.password[64] = '\0';
    config.areaLength = 100.0;
    config.areaWidth = 100.0;
    config.strokeSize = 10.0;
    config.eSteps = 100.0;
    config.turnSteps90 = 800;
    config.stepsToMoveHead = 6000;
    config.maxSpeed = 4000.0;
    config.acceleration = 2000.0;
    config.maxSpeedHead = 2400.0;
    config.accelerationHead = 4000.0;
    config.forceAP = false;
    config.cleaningPattern = 0;
    config.nozzleOffsetCm = 28.5f;
    config.reverseFactor = 1.14f;
    strcpy(config.magic, "RBT9");
    EEPROM.put(0, config);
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
    config.stepsToMoveHead = 6000;
    config.maxSpeed = 4000.0;
    config.acceleration = 2000.0;
    config.maxSpeedHead = 2400.0;
    config.accelerationHead = 4000.0;
    config.forceAP = false;
    config.cleaningPattern = 0;
    config.nozzleOffsetCm = 28.5f;
    config.reverseFactor = 1.14f;
    strcpy(config.magic, "RBT9");
  }
}

// Save configuration to EEPROM
void saveConfig() {
  strcpy(config.magic, "RBT9"); // Force correct magic
  EEPROM.put(0, config);
  applyMotorSettings();
}

// Apply current configuration variables to AccelStepper objects
void applyMotorSettings() {
  // Check for NaN or invalid configuration to protect drivers
  if (isnan(config.maxSpeed) || config.maxSpeed <= 0) config.maxSpeed = 4000.0;
  if (isnan(config.acceleration) || config.acceleration <= 0) config.acceleration = 2000.0;
  if (isnan(config.maxSpeedHead) || config.maxSpeedHead <= 0) config.maxSpeedHead = 2400.0;
  if (isnan(config.accelerationHead) || config.accelerationHead <= 0) config.accelerationHead = 4000.0;

  if (config.areaLength <= 0) config.areaLength = 100.0;
  if (config.areaWidth <= 0) config.areaWidth = 100.0;
  if (config.strokeSize <= 0) config.strokeSize = 10.0;
  if (config.eSteps <= 0) config.eSteps = 100.0;
  if (config.turnSteps90 <= 0) config.turnSteps90 = 800;
  if (config.stepsToMoveHead <= 0) config.stepsToMoveHead = 6000;
  if (config.cleaningPattern > 1) config.cleaningPattern = 0;
  if (isnan(config.nozzleOffsetCm) || config.nozzleOffsetCm < 0.0f || config.nozzleOffsetCm > 200.0f) config.nozzleOffsetCm = 28.5f;
  if (isnan(config.reverseFactor) || config.reverseFactor < 0.5f || config.reverseFactor > 2.0f) config.reverseFactor = 1.14f;

  noInterrupts();
  // Locomotion Steppers Y and X
  stepperY.setMaxSpeed(config.maxSpeed);
  stepperY.setAcceleration(config.acceleration);
  stepperX.setMaxSpeed(config.maxSpeed);
  stepperX.setAcceleration(config.acceleration);

  // Bumper Sweeper Stepper Z
  stepperZ.setMaxSpeed(config.maxSpeedHead);
  stepperZ.setAcceleration(config.accelerationHead);
  if (sweeperRunning) {
    stepperZ.setSpeed(sweeperMovingToB ? config.maxSpeedHead : -config.maxSpeedHead);
  }
  interrupts();
}

// Helper to set temporary steering speeds and accelerations for curve/pivot turns
void setSteeringSpeeds(float speedYFactor, float speedZFactor) {
  noInterrupts();
  stepperY.setMaxSpeed(config.maxSpeed * speedYFactor);
  stepperY.setAcceleration(config.acceleration * speedYFactor);
  stepperX.setMaxSpeed(config.maxSpeed * speedZFactor);
  stepperX.setAcceleration(config.acceleration * speedZFactor);
  interrupts();
}

// Helper to set fixed, independent turn speed and acceleration for 90°/180°/360° rotations
// so changing sequence config.maxSpeed never slows down turns
void setTurnSpeed(float turnSpeedSps) {
  noInterrupts();
  stepperY.setMaxSpeed(turnSpeedSps);
  stepperY.setAcceleration(TURN_ACCEL_SPS2);
  stepperX.setMaxSpeed(turnSpeedSps);
  stepperX.setAcceleration(TURN_ACCEL_SPS2);
  interrupts();
}

// Check and process active steering nudges (restoring full speed once the nudge distance is covered)
void checkSteeringNudge() {
  if (steeringActive) {
    if (steeringMotor == 'Y') {
      noInterrupts();
      long current = stepperY.currentPosition();
      long dist = stepperY.distanceToGo();
      interrupts();
      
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
        noInterrupts();
        stepperY.setMaxSpeed(config.maxSpeed);
        stepperY.setAcceleration(config.acceleration);
        interrupts();
        steeringActive = false;
        Serial.println("STEERING: Left steer complete. Y returned to full speed.");
      }
    }
    else if (steeringMotor == 'Z') {
      noInterrupts();
      long current = stepperX.currentPosition();
      long dist = stepperX.distanceToGo();
      interrupts();
      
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
        noInterrupts();
        stepperX.setMaxSpeed(config.maxSpeed);
        stepperX.setAcceleration(config.acceleration);
        interrupts();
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
  config.stepsToMoveHead = 6000; // 30 cm * 200 steps/cm
  config.maxSpeed = 4000.0;
  config.acceleration = 2000.0;
  config.maxSpeedHead = 2400.0;
  config.accelerationHead = 4000.0;
  config.forceAP = false;
  config.cleaningPattern = 0;
  config.nozzleOffsetCm = 28.5f;
  config.reverseFactor = 1.14f;
  strcpy(config.magic, "RBT9");
  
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
void startStraightPass(long steps, float headingOffsetDeg, RobotState nextState, long minBudget, bool reverse, const char* label) {
  (void)minBudget;
  movingBackwardStraight = reverse;
  passStartY = 0;
  passStartX = 0;
  targetPassSteps = abs(steps);
  if (imuPresent) {
    targetHeadingDegrees = normalizeAngleDeg(absoluteStartHeading + headingOffsetDeg);
    imuHeadingLock = true;
    lastPidTime = millis();
  }
  long yTarget = reverse ? -steps : steps;
  long xTarget = reverse ? steps : -steps;
  noInterrupts();
  stepperY.moveTo(yTarget);
  stepperX.moveTo(xTarget);
  if (sweeperRunning && (nextState == M_FWD_1 || nextState == M_FWD_2)) {
    stepperZ.moveTo(sweeperMovingToB ? config.stepsToMoveHead : 0);
    stepperZ.setSpeed(sweeperMovingToB ? config.maxSpeedHead : -config.maxSpeedHead);
  }
  robotState = nextState;
  interrupts();
  Serial.println(label);
}

void processRobotState() {
  if (autoRunning) {
    digitalWrite(ENABLE_PIN, LOW);

    if (accumulatedWidth >= config.areaWidth) {
      autoRunning = false;
      robotState = COMPLETED;
      if (!sweeperRunning && stepperZ.distanceToGo() == 0) {
        digitalWrite(ENABLE_PIN, HIGH);
      }
      Serial.println("TELEMETRY: Target area reached. Run completed.");
      return;
    }

    noInterrupts();
    bool stepsZero = (stepperY.distanceToGo() == 0 && stepperX.distanceToGo() == 0);
    interrupts();

    // Never end a straight line without targeting the locked Yaw
    bool yawAligned = true;
    if (imuPresent && imuHeadingLock && stepsZero) {
      float err = abs(normalizeAngleDeg(currentYawDegrees - targetHeadingDegrees));
      if (err > YAW_LOCK_TOLERANCE_DEG || yawEndAlignmentActive) {
        yawAligned = false; // processIMUHeadingCorrection() will step the outer wheel until aligned
      }
    }

    bool driveDone = (stepsZero && yawAligned && !yawEndAlignmentActive);

    if (driveDone) {
      setSteeringSpeeds(1.0, 1.0);
      steeringActive = false;
      yawStopY = false;
      yawStopX = false;
      movingBackwardStraight = false;
      noInterrupts();
      stepperY.setCurrentPosition(0);
      stepperX.setCurrentPosition(0);
      interrupts();

      long fwdSteps = (long)(config.areaLength * config.eSteps);
      long revFwdSteps = (long)(fwdSteps * config.reverseFactor);
      long strokeSteps = (long)(config.strokeSize * config.eSteps);
      long alignSteps = (long)(2.0f * config.nozzleOffsetCm * config.eSteps * config.reverseFactor);

      switch (robotState) {
        case IDLE:
        case M_ALIGN_2:
          startStraightPass(fwdSteps, 0.0f, M_FWD_1, 200L, false, "SEQ: Fwd pass.");
          break;

        case TURN_L_2:
          if (config.cleaningPattern == 0 && alignSteps > 0) {
            startStraightPass(alignSteps, 0.0f, M_ALIGN_2, 100L, true, "SEQ: Align 2 (rev).");
          } else {
            startStraightPass(fwdSteps, 0.0f, M_FWD_1, 200L, false, "SEQ: Fwd pass.");
          }
          break;

        case M_FWD_1:
          accumulatedWidth = min(config.areaWidth, accumulatedWidth + config.strokeSize);
          if (accumulatedWidth >= config.areaWidth) {
            autoRunning = false;
            robotState = COMPLETED;
            if (!sweeperRunning && stepperZ.distanceToGo() == 0) digitalWrite(ENABLE_PIN, HIGH);
            Serial.println("TELEMETRY: Run completed.");
          } else {
            startIMUTurn(90.0, TURN_R_1); // 90 deg CW
          }
          break;

        case TURN_R_1:
          startStraightPass(strokeSteps, 90.0f, M_STRK_1, 100L, false, "SEQ: Stroke 1.");
          break;

        case M_STRK_1:
          startIMUTurn(config.cleaningPattern == 1 ? -90.0f : 90.0f, TURN_R_2);
          break;

        case TURN_R_2:
          if (config.cleaningPattern == 1) {
            startStraightPass(revFwdSteps, 0.0f, M_FWD_2, 200L, true, "SEQ: Return pass (rev).");
          } else if (alignSteps > 0) {
            startStraightPass(alignSteps, 180.0f, M_ALIGN_1, 100L, true, "SEQ: Align 1 (rev).");
          } else {
            startStraightPass(fwdSteps, 180.0f, M_FWD_2, 200L, false, "SEQ: Return pass.");
          }
          break;

        case M_ALIGN_1:
          startStraightPass(fwdSteps, 180.0f, M_FWD_2, 200L, false, "SEQ: Return pass.");
          break;

        case M_FWD_2:
          accumulatedWidth = min(config.areaWidth, accumulatedWidth + config.strokeSize);
          if (accumulatedWidth >= config.areaWidth) {
            autoRunning = false;
            robotState = COMPLETED;
            if (!sweeperRunning && stepperZ.distanceToGo() == 0) digitalWrite(ENABLE_PIN, HIGH);
            Serial.println("TELEMETRY: Run completed.");
          } else {
            startIMUTurn(config.cleaningPattern == 1 ? 90.0f : -90.0f, TURN_L_1);
          }
          break;

        case TURN_L_1:
          startStraightPass(strokeSteps, 90.0f, M_STRK_2, 100L, false, "SEQ: Stroke 2.");
          break;

        case M_STRK_2:
          startIMUTurn(-90.0, TURN_L_2); // 90 deg CCW back to 0 deg
          break;

        default:
          break;
      }
    }
  } else {
    if (!sweeperRunning && stepperY.distanceToGo() == 0 && stepperX.distanceToGo() == 0 && stepperZ.distanceToGo() == 0) {
      digitalWrite(ENABLE_PIN, HIGH);
    }
  }
}

// Start the bumper sweeper (Z axis) oscillating in a loop: Point A (0) <-> Point B (config.stepsToMoveHead)
void startSweeper() {
  digitalWrite(ENABLE_PIN, LOW);

  noInterrupts();
  sweeperPauseTicks = 0;
  stepperZ.setMaxSpeed(config.maxSpeedHead);
  long curPos = stepperZ.currentPosition();
  if (curPos >= config.stepsToMoveHead) {
    sweeperMovingToB = false;
    stepperZ.moveTo(0);
    stepperZ.setSpeed(-config.maxSpeedHead);
  } else {
    sweeperMovingToB = true;
    stepperZ.moveTo(config.stepsToMoveHead);
    stepperZ.setSpeed(config.maxSpeedHead);
  }
  sweeperRunning = true;
  interrupts();

  Serial.print("SWEEPER: Started constant-speed A<->B loop (0 to ");
  Serial.print(config.stepsToMoveHead);
  Serial.print(" steps @ ");
  Serial.print(config.maxSpeedHead);
  Serial.println(" steps/s).");
}

// Stop the bumper sweeper smoothly
void stopSweeper() {
  noInterrupts();
  sweeperRunning = false;
  sweeperPauseTicks = 0;
  stepperZ.setSpeed(0);
  stepperZ.moveTo(stepperZ.currentPosition());
  interrupts();
  Serial.println("SWEEPER: Stopped.");
}

// Non-blocking loop handler for the Z-axis bumper sweeper (A -> B -> A turnaround is handled in timer_callback ISR)
void processSweeper() {
  if (!sweeperRunning) return;
  digitalWrite(ENABLE_PIN, LOW);
}

void executeJog(char motor, long steps) {
  digitalWrite(ENABLE_PIN, LOW);
  if (motor == 'Y') {
    setSteeringSpeeds(1.0, 1.0);
    noInterrupts();
    stepperY.move(steps);
    interrupts();
  } else if (motor == 'X') {
    setSteeringSpeeds(1.0, 1.0);
    noInterrupts();
    stepperX.move(steps);
    interrupts();
  } else if (motor == 'F') {
    movingBackwardStraight = false;
    yawEndAlignmentActive = false;
    yawStopY = false;
    yawStopX = false;
    if (imuPresent) { updateIMU(); targetHeadingDegrees = currentYawDegrees; imuHeadingLock = true; isManualJoggingStraight = true; lastPidTime = millis(); }
    setSteeringSpeeds(1.0, 1.0);
    noInterrupts();
    passStartY = stepperY.currentPosition();
    passStartX = stepperX.currentPosition();
    targetPassSteps = abs(steps);
    stepperY.move(steps);
    stepperX.move(-steps);
    interrupts();
  } else if (motor == 'B') {
    movingBackwardStraight = true;
    yawEndAlignmentActive = false;
    yawStopY = false;
    yawStopX = false;
    if (imuPresent) { updateIMU(); targetHeadingDegrees = currentYawDegrees; imuHeadingLock = true; isManualJoggingStraight = true; lastPidTime = millis(); }
    setSteeringSpeeds(1.0, 1.0);
    noInterrupts();
    passStartY = stepperY.currentPosition();
    passStartX = stepperX.currentPosition();
    targetPassSteps = abs(steps);
    stepperY.move(-steps);
    stepperX.move(steps);
    interrupts();
  } else if (motor == 'L') {
    noInterrupts();
    long remY = stepperY.distanceToGo();
    long remX = stepperX.distanceToGo();
    long curY = stepperY.currentPosition();
    interrupts();
    if (remY != 0 || remX != 0) {
      long steerSteps = 800;
      long dir = (remY > 0) ? 1 : -1;
      long actualSteerSteps = min(steerSteps, abs(remY));
      if (actualSteerSteps > 50) {
        steeringActive = true;
        steeringMotor = 'Y';
        steeringEndPos = curY + (dir * actualSteerSteps);
        noInterrupts();
        stepperY.setMaxSpeed(config.maxSpeed * STEERING_INNER_FACTOR);
        stepperY.setAcceleration(config.acceleration * STEERING_INNER_FACTOR);
        interrupts();
      }
    } else {
      setSteeringSpeeds(STEERING_INNER_FACTOR, 1.0);
      noInterrupts();
      stepperY.move(steps * STEERING_INNER_FACTOR);
      stepperX.move(-steps);
      curY = stepperY.currentPosition();
      interrupts();
      steeringActive = true;
      steeringMotor = 'Y';
      steeringEndPos = curY + min(800L, (long)(steps * STEERING_INNER_FACTOR));
    }
  } else if (motor == 'R') {
    noInterrupts();
    long remY = stepperY.distanceToGo();
    long remX = stepperX.distanceToGo();
    long curX = stepperX.currentPosition();
    interrupts();
    if (remY != 0 || remX != 0) {
      long steerSteps = 800;
      long dir = (remX > 0) ? 1 : -1;
      long actualSteerSteps = min(steerSteps, abs(remX));
      if (actualSteerSteps > 50) {
        steeringActive = true;
        steeringMotor = 'Z';
        steeringEndPos = curX + (dir * actualSteerSteps);
        noInterrupts();
        stepperX.setMaxSpeed(config.maxSpeed * STEERING_INNER_FACTOR);
        stepperX.setAcceleration(config.acceleration * STEERING_INNER_FACTOR);
        interrupts();
      }
    } else {
      setSteeringSpeeds(1.0, STEERING_INNER_FACTOR);
      noInterrupts();
      stepperY.move(steps);
      stepperX.move(-steps * STEERING_INNER_FACTOR);
      curX = stepperX.currentPosition();
      interrupts();
      steeringActive = true;
      steeringMotor = 'Z';
      steeringEndPos = curX - min(800L, (long)(steps * STEERING_INNER_FACTOR));
    }
  } else if (motor == 'A') {
    if (imuPresent) {
      performing360Turn = true;
      startIMUTurn(360.0, IDLE);
    } else {
      setTurnSpeed(TURN_FAST_SPEED_SPS);
      noInterrupts();
      stepperY.move(config.turnSteps90 * 4);
      stepperX.move(config.turnSteps90 * 4);
      interrupts();
    }
  } else if (motor == 'Q') {
    performing360Turn = false;
    if (imuPresent) startIMUTurn(-90.0, IDLE);
    else { setTurnSpeed(TURN_FAST_SPEED_SPS); noInterrupts(); stepperY.move(-config.turnSteps90); stepperX.move(-config.turnSteps90); interrupts(); }
  } else if (motor == 'E') {
    performing360Turn = false;
    if (imuPresent) startIMUTurn(90.0, IDLE);
    else { setTurnSpeed(TURN_FAST_SPEED_SPS); noInterrupts(); stepperY.move(config.turnSteps90); stepperX.move(config.turnSteps90); interrupts(); }
  } else if (motor == 'Z') {
    performing360Turn = false;
    if (imuPresent) startIMUTurn(-180.0, IDLE);
    else { setTurnSpeed(TURN_FAST_SPEED_SPS); noInterrupts(); stepperY.move(-config.turnSteps90 * 2); stepperX.move(-config.turnSteps90 * 2); interrupts(); }
  } else if (motor == 'C') {
    performing360Turn = false;
    if (imuPresent) startIMUTurn(180.0, IDLE);
    else { setTurnSpeed(TURN_FAST_SPEED_SPS); noInterrupts(); stepperY.move(config.turnSteps90 * 2); stepperX.move(config.turnSteps90 * 2); interrupts(); }
  }
}

void startAutoSequence() {
  noInterrupts();
  stepperY.setCurrentPosition(0);
  stepperX.setCurrentPosition(0);
  yawStopY = false;
  yawStopX = false;
  steerStopY = false;
  steerStopX = false;
  interrupts();
  setSteeringSpeeds(1.0, 1.0);
  steeringActive = false;
  yawEndAlignmentActive = false;
  isManualJoggingStraight = false;
  movingBackwardStraight = false;
  imuHeadingLock = false;
  performing360Turn = false;
  imu360PassedHalfway = false;
  imuTurnInCreepPhase = false;
  targetPassSteps = 0;
  autoRunning = true;
  if (robotState == COMPLETED) accumulatedWidth = 0.0;
  robotState = IDLE;
  if (imuPresent) {
    updateIMU();
    absoluteStartHeading = currentYawDegrees;
  }
}

void stopAutoSequence(bool stopSweeperToo) {
  autoRunning = false;
  isManualJoggingStraight = false;
  yawEndAlignmentActive = false;
  imuHeadingLock = false;
  performing360Turn = false;
  imu360PassedHalfway = false;
  imuTurnInCreepPhase = false;
  steeringActive = false;
  targetPassSteps = 0;
  noInterrupts();
  yawStopY = false;
  yawStopX = false;
  steerStopY = false;
  steerStopX = false;
  if (stopSweeperToo) {
    sweeperRunning = false;
    sweeperPauseTicks = 0;
    stepperZ.stop();
  }
  stepperY.stop();
  stepperX.stop();
  interrupts();
  if (robotState == IMU_TURN) robotState = IDLE;
  if (stopSweeperToo || !sweeperRunning) digitalWrite(ENABLE_PIN, HIGH);
}

void resetAutoSequence() {
  stopAutoSequence(true);
  noInterrupts();
  stepperZ.setCurrentPosition(0);
  interrupts();
  setSteeringSpeeds(1.0, 1.0);
  robotState = IDLE;
  targetPassSteps = 0;
  accumulatedWidth = 0.0;
  headLaps = 0;
}

// Parse Serial Command Protocols
void handleSerialCommands() {
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();

    if (input.length() == 0) return;

    if (input.equals("START")) {
      startAutoSequence();
      Serial.println("SUCCESS: Started.");
    }
    else if (input.equals("STOP")) {
      stopAutoSequence(true);
      Serial.println("SUCCESS: Stopped.");
    }
    else if (input.equals("SWEEPER:START")) {
      startSweeper();
    }
    else if (input.equals("SWEEPER:STOP")) {
      stopSweeper();
    }
    else if (input.equals("SWEEPER:TOGGLE")) {
      if (sweeperRunning) stopSweeper();
      else startSweeper();
    }
    else if (input.startsWith("SWEEPER:CONFIG:")) {
      // Format: SWEEPER:CONFIG:STEPS:SPEED
      int colon3 = input.indexOf(':', 15);
      if (colon3 > 15) {
        long steps = input.substring(15, colon3).toInt();
        float speed = input.substring(colon3 + 1).toFloat();
        if (steps > 0) config.stepsToMoveHead = steps;
        if (speed > 0) config.maxSpeedHead = speed;
        saveConfig();
        Serial.println("SUCCESS: Sweeper config updated.");
      }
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
          if (motor == 'Z') motor = 'X';
          if (motor == 'A' && imuPresent) autoRunning = true;
          executeJog(motor, steps);
          Serial.println("SUCCESS: Jog executed.");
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
      resetAutoSequence();
      Serial.println("SYSTEM RESET.");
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

void sendHttpJson(WiFiClient &client, const char* statusLine, const char* body) {
  client.print("HTTP/1.1 ");
  client.print(statusLine);
  client.print("\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\nAccess-Control-Allow-Private-Network: true\r\n");
  if (body) {
    client.print("Content-Length: ");
    client.print(strlen(body));
    client.print("\r\nConnection: close\r\n\r\n");
    client.print(body);
  } else {
    client.print("Connection: close\r\n\r\n");
  }
}

// Handle HTTP API (Wi-Fi Dashboard connection)
void handleHttpClient() {
  WiFiClient client = server.available();
  if (client) {
    // 1. Wait up to 50ms for the first byte of HTTP data while keeping Serial1 (IMU) drained
    unsigned long startWait = millis();
    while (client.connected() && !client.available() && (millis() - startWait < 50)) {
      if (imuPresent) updateIMU();
      delay(1);
    }
    
    if (client.available()) {
      String currentLine = "";
      String requestHeader = "";
      bool isFirstLine = true;
      long contentLength = 0;
      
      unsigned long timeout = millis();
      // 2. Parse request headers with a rolling 40ms timeout
      while (client.connected() && (millis() - timeout < 40)) {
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
                  client.print("HTTP/1.1 204 No Content\r\nAccess-Control-Allow-Origin: *\r\nAccess-Control-Allow-Methods: POST, GET, OPTIONS\r\nAccess-Control-Allow-Headers: Content-Type, Accept\r\nAccess-Control-Allow-Private-Network: true\r\nConnection: close\r\n\r\n");
                  break;
                }
                
                // GET Telemetry Status
                else if (requestHeader.startsWith("GET /api/status")) {
                  sendHttpJson(client, "200 OK", nullptr);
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
                    sendHttpJson(client, "200 OK", "{\"status\":\"ok\"}");
                  } else {
                    sendHttpJson(client, "400 Bad Request", "{\"status\":\"error\"}");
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
                      executeJog(motor, steps);
                      sendHttpJson(client, "200 OK", "{\"status\":\"ok\"}");
                    } else {
                      sendHttpJson(client, "400 Bad Request", "{\"status\":\"error\",\"message\":\"Cannot jog while auto-running\"}");
                    }
                  } else {
                    sendHttpJson(client, "400 Bad Request", "{\"status\":\"error\",\"message\":\"Invalid jog path\"}");
                  }
                }
                // POST Sweeper Control (Start / Stop / Toggle with optional steps, speed & accel)
                else if (requestHeader.startsWith("POST /api/sweeper/start")) {
                  int prefixLen = 23;
                  if (requestHeader.length() > prefixLen && requestHeader.charAt(prefixLen) == '/') {
                    int firstSlash = prefixLen + 1;
                    int secondSlash = requestHeader.indexOf('/', firstSlash);
                    int spaceIdx = requestHeader.indexOf(' ', firstSlash);
                    if (secondSlash > firstSlash && (spaceIdx < 0 || secondSlash < spaceIdx)) {
                      long steps = requestHeader.substring(firstSlash, secondSlash).toInt();
                      int thirdSlash = requestHeader.indexOf('/', secondSlash + 1);
                      int endSpeed = (thirdSlash > secondSlash && (spaceIdx < 0 || thirdSlash < spaceIdx)) ? thirdSlash : (spaceIdx > 0 ? spaceIdx : requestHeader.length());
                      float speed = requestHeader.substring(secondSlash + 1, endSpeed).toFloat();
                      if (thirdSlash > secondSlash && (spaceIdx < 0 || thirdSlash < spaceIdx)) {
                        float accel = requestHeader.substring(thirdSlash + 1, spaceIdx > 0 ? spaceIdx : requestHeader.length()).toFloat();
                        if (accel > 0) config.accelerationHead = accel;
                      }
                      if (steps > 0) config.stepsToMoveHead = steps;
                      if (speed > 0) config.maxSpeedHead = speed;
                      saveConfig();
                    }
                  }
                  startSweeper();
                  sendHttpJson(client, "200 OK", "{\"status\":\"ok\",\"sweeperRunning\":1}");
                }
                else if (requestHeader.startsWith("POST /api/sweeper/stop")) {
                  stopSweeper();
                  sendHttpJson(client, "200 OK", "{\"status\":\"ok\",\"sweeperRunning\":0}");
                }
                else if (requestHeader.startsWith("POST /api/sweeper/toggle")) {
                  if (sweeperRunning) stopSweeper();
                  else startSweeper();
                  sendHttpJson(client, "200 OK", sweeperRunning ? "{\"status\":\"ok\",\"sweeperRunning\":1}" : "{\"status\":\"ok\",\"sweeperRunning\":0}");
                }
                else if (requestHeader.startsWith("POST /api/measure/area")) {
                  measureAreaActive = true;
                  measureStraightActive = false;
                  measuredLengthCm = 0.0;
                  measuredWidthCm = 0.0;
                  measureStartHeading = currentYawDegrees;
                  sendHttpJson(client, "200 OK", "{\"status\":\"ok\",\"message\":\"Area Measurement Started\"}");
                }
                else if (requestHeader.startsWith("POST /api/measure/straight")) {
                  measureStraightActive = true;
                  measureAreaActive = false;
                  measuredStraightCm = 0.0;
                  sendHttpJson(client, "200 OK", "{\"status\":\"ok\",\"message\":\"Straight Measurement Started\"}");
                }
                else if (requestHeader.startsWith("POST /api/reset_laps")) {
                  accumulatedWidth = 0.0;
                  sendHttpJson(client, "200 OK", "{\"status\":\"ok\",\"message\":\"Laps Reset\"}");
                }
                else if (requestHeader.startsWith("POST /api/reset")) {
                  resetAutoSequence();
                  sendHttpJson(client, "200 OK", "{\"status\":\"ok\",\"message\":\"Process Reset\"}");
                }
                else if (requestHeader.startsWith("POST /api/unlock_yaw")) {
                  imuHeadingLock = false;
                  isManualJoggingStraight = false;
                  yawEndAlignmentActive = false;
                  targetPassSteps = 0;
                  yawStopY = false;
                  yawStopX = false;
                  setSteeringSpeeds(1.0, 1.0);
                  sendHttpJson(client, "200 OK", "{\"status\":\"ok\",\"message\":\"Yaw Lock Released\"}");
                }
                // POST Operations
                else if (requestHeader.startsWith("POST /api/start")) {
                  startAutoSequence();
                  sendHttpJson(client, "200 OK", "{\"status\":\"ok\",\"message\":\"Running\"}");
                }
                else if (requestHeader.startsWith("POST /api/stop")) {
                  stopAutoSequence(false);
                  sendHttpJson(client, "200 OK", "{\"status\":\"ok\",\"message\":\"Stopped\"}");
                }
                else if (requestHeader.startsWith("POST /api/pattern/")) {
                  uint8_t pat = (requestHeader.charAt(18) == '1') ? 1 : 0;
                  config.cleaningPattern = pat;
                  saveConfig();
                  sendHttpJson(client, "200 OK", pat ? "{\"status\":\"ok\",\"cleaningPattern\":1}" : "{\"status\":\"ok\",\"cleaningPattern\":0}");
                }
                else if (requestHeader.startsWith("POST /api/reboot")) {
                  sendHttpJson(client, "200 OK", "{\"status\":\"ok\",\"message\":\"Rebooting\"}");
                  client.flush();
                  delay(50);
                  client.stop();
                  delay(400);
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
                  
                  const char* b = body.c_str();
                  const char* p;
                  if ((p = strstr(b, "\"areaLength\":"))) { float v = atof(p + 13); if (v > 0) config.areaLength = v; }
                  if ((p = strstr(b, "\"areaWidth\":"))) { float v = atof(p + 12); if (v > 0) config.areaWidth = v; }
                  if ((p = strstr(b, "\"strokeSize\":"))) { float v = atof(p + 13); if (v > 0) config.strokeSize = v; }
                  if ((p = strstr(b, "\"eSteps\":"))) { float v = atof(p + 9); if (v > 0) config.eSteps = v; }
                  if ((p = strstr(b, "\"turnSteps90\":"))) { long v = atol(p + 14); if (v > 0) config.turnSteps90 = v; }
                  if ((p = strstr(b, "\"stepsToMoveHead\":"))) { long v = atol(p + 18); if (v > 0) config.stepsToMoveHead = v; }
                  if ((p = strstr(b, "\"maxSpeed\":"))) { float v = atof(p + 11); if (v > 0) config.maxSpeed = v; }
                  if ((p = strstr(b, "\"maxSpeedHead\":"))) { float v = atof(p + 15); if (v > 0) config.maxSpeedHead = v; }
                  if ((p = strstr(b, "\"accelerationHead\":"))) { float v = atof(p + 19); if (v > 0) config.accelerationHead = v; }
                  if ((p = strstr(b, "\"forceAP\":"))) { config.forceAP = (atoi(p + 10) == 1); }
                  if ((p = strstr(b, "\"cleaningPattern\":"))) { int v = atoi(p + 18); config.cleaningPattern = (v == 1) ? 1 : 0; }
                  if ((p = strstr(b, "\"nozzleOffsetCm\":"))) { float v = atof(p + 17); if (v >= 0.0f && v <= 200.0f) config.nozzleOffsetCm = v; }
                  if ((p = strstr(b, "\"reverseFactor\":"))) { float v = atof(p + 16); if (v >= 0.5f && v <= 2.0f) config.reverseFactor = v; }
                  
                  saveConfig();
                  sendHttpJson(client, "200 OK", "{\"status\":\"ok\",\"message\":\"Configuration applied successfully over Wi-Fi\"}");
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
                        sendHttpJson(client, "200 OK", "{\"status\":\"success\",\"message\":\"Update success. Rebooting...\"}");
                        client.flush();
                        delay(50);
                        client.stop();
                        delay(500);
                        InternalStorage.apply();
                      } else {
                        sendHttpJson(client, "400 Bad Request", "{\"status\":\"error\",\"message\":\"Incomplete file transfer.\"}");
                      }
                    } else {
                      sendHttpJson(client, "500 Internal Server Error", "{\"status\":\"error\",\"message\":\"Failed to open internal storage.\"}");
                    }
                  } else {
                    sendHttpJson(client, "400 Bad Request", "{\"status\":\"error\",\"message\":\"Missing Content-Length\"}");
                  }
                  break;
                }
                else {
                  // Serve mobile-friendly controller dashboard
                  client.print("HTTP/1.1 200 OK\r\nContent-Type: text/html\r\nConnection: close\r\n\r\n");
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

  noInterrupts();
  long posY = stepperY.currentPosition();
  long posX = stepperX.currentPosition();
  long posZ = stepperZ.currentPosition();
  interrupts();

  // Compute real-time pass progress using true center odometry
  long curPassSteps = (abs(posY) + abs(posX)) / 2;
  float passCm = (config.eSteps > 0.0f) ? ((float)curPassSteps / config.eSteps) : 0.0f;
  float liveAccumulatedWidth = accumulatedWidth;
  if (autoRunning && (robotState == M_FWD_1 || robotState == M_FWD_2) && config.areaLength > 0.0f) {
    float passRatio = constrain(passCm / config.areaLength, 0.0f, 0.999f);
    liveAccumulatedWidth = min(config.areaWidth, accumulatedWidth + (passRatio * config.strokeSize));
  }

  snprintf(buf, maxLen, 
    "{\"state\":\"%s\",\"accumulatedWidth\":%.2f,\"areaWidth\":%.2f,\"areaLength\":%.2f,\"strokeSize\":%.2f,\"eSteps\":%.2f,\"turnSteps90\":%ld,\"nozzlePos\":%ld,\"sweeperRunning\":%d,\"robotX\":%ld,\"robotY\":%ld,\"stepsToMoveHead\":%ld,\"maxSpeed\":%.1f,\"maxSpeedHead\":%.1f,\"accelHead\":%.1f,\"wifi_status\":%d,\"ip_address\":\"%s\",\"ssid\":\"%s\",\"rssi\":%d,\"forceAP\":%d,\"imuPresent\":%d,\"yaw\":%.2f,\"measL\":%.2f,\"measW\":%.2f,\"measS\":%.2f,\"lockedHeading\":%.2f,\"isHeadingLocked\":%d,\"cleaningPattern\":%d,\"nozzleOffsetCm\":%.1f,\"reverseFactor\":%.2f}",
    stateStr, liveAccumulatedWidth, config.areaWidth, config.areaLength, config.strokeSize, config.eSteps, config.turnSteps90, posZ, sweeperRunning ? 1 : 0, posY, posX,
    config.stepsToMoveHead, config.maxSpeed, config.maxSpeedHead, config.accelerationHead, wifiStatus, ipStr, currentSSID, rssi, config.forceAP ? 1 : 0, imuPresent ? 1 : 0, currentYawDegrees,
    measuredLengthCm, measuredWidthCm, measuredStraightCm, targetHeadingDegrees, imuHeadingLock ? 1 : 0, (int)config.cleaningPattern, config.nozzleOffsetCm, config.reverseFactor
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
const char INDEX_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html><html><head><meta name="viewport" content="width=device-width,initial-scale=1"><title>AquaShield Control</title><style>
body{margin:0;font-family:system-ui,-apple-system,sans-serif;background:#0d1117;color:#c9d1d9;display:flex;flex-direction:column;align-items:center;padding:16px;box-sizing:border-box}
.card{background:rgba(255,255,255,.03);backdrop-filter:blur(12px);-webkit-backdrop-filter:blur(12px);border:1px solid rgba(255,255,255,.08);border-radius:16px;padding:16px;width:100%;max-width:360px;margin-bottom:16px;box-sizing:border-box;box-shadow:0 8px 32px rgba(0,0,0,.37)}
h2{margin:0 0 12px;font-size:1.1rem;text-align:center;color:#58a6ff;text-transform:uppercase;letter-spacing:1px}
.status-row{display:flex;justify-content:space-between;margin-bottom:8px;font-size:.9rem}
.badge{padding:2px 8px;border-radius:12px;background:#21262d;font-weight:bold;color:#8b949e}
.badge.active{background:rgba(56,189,248,.15);color:#38bdf8}
.progress-bar{height:10px;background:#21262d;border-radius:5px;overflow:hidden;margin:12px 0}
.progress-fill{height:100%;width:0%;background:#238636;transition:width .3s;box-shadow:0 0 8px #238636}
.btn-grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
button{background:#21262d;border:1px solid rgba(255,255,255,.1);color:#c9d1d9;padding:12px;border-radius:8px;font-size:.95rem;cursor:pointer;display:flex;align-items:center;justify-content:center;font-weight:bold;transition:all .1s}
button:active{background:#30363d;transform:scale(.98)}
.btn-start{background:#238636;color:#fff;border-color:#2ea043}.btn-start:active{background:#2ea043}
.btn-stop{background:#da3637;color:#fff;border-color:#f85149}.btn-stop:active{background:#f85149}
.btn-pat{padding:8px;font-size:.82rem}.btn-pat.on{background:#1f6feb;color:#fff;border-color:#58a6ff}
.dpad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;max-width:240px;margin:16px auto}
.dpad button{height:60px;padding:0;font-size:1.4rem}
.dpad .center-btn{font-size:.8rem;background:rgba(255,255,255,.05);color:#58a6ff}
.dpad .tbtn{font-size:.8rem;background:rgba(255,255,255,.08);color:#c9d1d9}
.step-cfg{display:flex;justify-content:space-between;align-items:center;margin-top:12px;font-size:.9rem}
select,input{width:80px;background:#21262d;color:#c9d1d9;border:1px solid rgba(255,255,255,.1);padding:6px;border-radius:4px;outline:none}
</style></head><body>
<div class="card">
<h2>AquaShield Status</h2>
<div class="status-row"><span>State:</span><span id="state" class="badge">CONNECTING</span></div>
<div class="status-row"><span>Heading (Yaw):</span><span id="yaw-val" style="font-weight:bold;color:#38bdf8">--&deg;</span></div>
<div class="status-row"><span>Locked Yaw:</span><div style="display:flex;align-items:center;gap:8px"><span id="locked-yaw-val" style="font-weight:bold;color:#8b949e">OFF</span><button onclick="sendCmd('/api/unlock_yaw')" style="padding:2px 8px;font-size:.7rem;background:rgba(255,255,255,.1)">Release</button></div></div>
<div class="status-row"><span>Area Covered:</span><span id="laps">0.0 / 0.0</span></div>
<div class="status-row"><span>Pass Moved:</span><span id="pass-moved" style="font-weight:bold;color:#34d399">0.0 / 0.0 cm</span></div>
<div class="progress-bar"><div id="progress" class="progress-fill"></div></div>
<div class="btn-grid" style="margin-bottom:8px">
<button id="btn-pat-0" onclick="setPattern(0)" class="btn-pat on">U-Turn (180&deg;)</button>
<button id="btn-pat-1" onclick="setPattern(1)" class="btn-pat">Fwd / Rev (0&deg;)</button>
</div>
<canvas id="viz" width="280" height="140" style="width:100%;height:auto;border-radius:6px;background:#0d1117;border:1px solid rgba(255,255,255,.1);margin-top:4px"></canvas>
<div class="btn-grid" style="grid-template-columns:1fr 1fr 1fr;margin-top:8px">
<button onclick="sendCmd('/api/start')" class="btn-start">START</button>
<button onclick="sendCmd('/api/stop')" class="btn-stop">STOP</button>
<button onclick="sendCmd('/api/reset')" style="background:#e55757;color:#fff;border-color:#f77171">RESET</button>
</div></div>
<div class="card">
<h2>Bumper Sweeper (A &harr; B)</h2>
<div class="status-row"><span>Sweeper State:</span><span id="sweeper-state" class="badge">STOPPED</span></div>
<div class="status-row"><span>Position (A &rarr; B):</span><span id="sweeper-pos" style="font-weight:bold;color:#38bdf8">0 / 6000 steps (0.0 cm)</span></div>
<div class="step-cfg"><span>Distance (cm):</span><input type="number" id="m-sweep-cm" value="30" step="0.5"/></div>
<div class="step-cfg"><span>Distance (Steps @ 200/cm):</span><input type="number" id="m-sweep-steps" value="6000"/></div>
<div class="step-cfg"><span>Sweeper Speed (steps/s):</span><input type="number" id="m-sweep-speed" value="2400"/></div>
<div class="step-cfg"><span>Sweeper Accel (steps/s&sup2;):</span><input type="number" id="m-sweep-accel" value="4000"/></div>
<div class="btn-grid" style="margin-top:12px"><button id="btn-sweeper-toggle" onclick="toggleSweeper()" class="btn-start" style="grid-column:span 2">START SWEEPER (A &harr; B)</button></div>
</div>
<div class="card">
<h2>Jog Control</h2>
<div class="dpad">
<button onclick="jog('Q')" class="tbtn">90&deg;<br>LEFT</button>
<button id="btn-up">&#9650;</button>
<button onclick="jog('E')" class="tbtn">90&deg;<br>RIGHT</button>
<button id="btn-left">&#9664;</button>
<button onclick="jog('A')" class="center-btn">TURN<br>360</button>
<button id="btn-right">&#9654;</button>
<button onclick="jog('Z')" class="tbtn">180&deg;<br>LEFT</button>
<button id="btn-down">&#9660;</button>
<button onclick="jog('C')" class="tbtn">180&deg;<br>RIGHT</button>
</div>
<div class="step-cfg"><span>Distance Travelled:</span><span id="distanceTravelled" style="font-weight:bold;color:#58a6ff">0.00 cm</span></div>
</div>
<div class="card">
<h2>Measurement Tools</h2>
<div class="btn-grid" style="margin-bottom:12px">
<button onclick="sendCmd('/api/measure/area')" style="background:#0284c7;color:#fff;border-color:#38bdf8">Meas Area (Btn A)</button>
<button onclick="sendCmd('/api/measure/straight')" style="background:#059669;color:#fff;border-color:#34d399">Meas Str (Btn B)</button>
</div>
<div class="step-cfg"><span>Meas Length:</span><span id="measL" style="font-weight:bold;color:#58a6ff">0.00 cm</span></div>
<div class="step-cfg"><span>Meas Width:</span><span id="measW" style="font-weight:bold;color:#58a6ff">0.00 cm</span></div>
<div class="step-cfg"><span>Meas Straight:</span><span id="measS" style="font-weight:bold;color:#34d399">0.00 cm</span></div>
</div>
<div class="card">
<h2>Sequence Parameters</h2>
<div class="step-cfg"><span>E-Steps (Steps/cm):</span><input type="number" id="eSteps" value="100"/></div>
<div class="step-cfg"><span>Area Length (cm):</span><input type="number" id="m-area-length" value="100"/></div>
<div class="step-cfg"><span>Area Width (cm):</span><input type="number" id="m-area-width" value="100"/></div>
<div class="step-cfg"><span>Stroke Size (cm):</span><input type="number" id="m-stroke-size" value="10"/></div>
<div class="step-cfg"><span>Nozzle Offset (cm):</span><input type="number" id="m-nozzle-offset" value="28.5" step="0.5"/></div>
<div class="step-cfg"><span>Reverse Factor:</span><input type="number" id="m-rev-factor" value="1.14" step="0.01"/></div>
<div class="step-cfg"><span>Turn 90 Steps:</span><input type="number" id="m-turn-steps" value="800"/></div>
<div class="step-cfg"><span>Max Speed:</span><input type="number" id="m-max-speed" value="1000"/></div>
<div class="btn-grid" style="margin-top:12px"><button onclick="saveCfg()" class="btn-start" style="grid-column:span 2">Save Config</button></div>
</div>
<script>
const $=id=>document.getElementById(id),SW_CM=200;
let sweeperActive=false,isMovingF=false,isMovingB=false,startPos=null,currentY=0,curPat=0;
const elSwCm=$('m-sweep-cm'),elSwSt=$('m-sweep-steps'),elSwSp=$('m-sweep-speed'),elSwAc=$('m-sweep-accel'),elES=$('eSteps');
elSwCm.addEventListener('input',()=>{elSwSt.value=Math.round((parseFloat(elSwCm.value)||0)*SW_CM);});
elSwSt.addEventListener('input',()=>{elSwCm.value=((parseInt(elSwSt.value)||0)/SW_CM).toFixed(1);});
function setPattern(p){curPat=p;syncPatUI(p);fetch('/api/pattern/'+p,{method:'POST'}).then(r=>r.json()).then(()=>updateStatus()).catch(console.error);}
function syncPatUI(p){$('btn-pat-0').classList.toggle('on',p===0);$('btn-pat-1').classList.toggle('on',p===1);}
function toggleSweeper(){
const a=Math.max(50,parseFloat(elSwAc.value)||4000);
const u=sweeperActive?'/api/sweeper/stop':('/api/sweeper/start/'+(parseInt(elSwSt.value)||6000)+'/'+(parseFloat(elSwSp.value)||2400)+'/'+a);
fetch(u,{method:'POST'}).then(r=>r.json()).then(()=>updateStatus()).catch(console.error);
}
function saveCfg(){
const payload={
areaLength:parseFloat($('m-area-length').value),areaWidth:parseFloat($('m-area-width').value),
strokeSize:parseFloat($('m-stroke-size').value),turnSteps90:parseInt($('m-turn-steps').value),
eSteps:parseFloat(elES.value),maxSpeed:parseFloat($('m-max-speed').value),
stepsToMoveHead:parseInt(elSwSt.value)||6000,maxSpeedHead:parseFloat(elSwSp.value)||2400,
accelerationHead:Math.max(50,parseFloat(elSwAc.value)||4000),
cleaningPattern:curPat,nozzleOffsetCm:Math.max(0,parseFloat($('m-nozzle-offset').value)||0),
reverseFactor:parseFloat($('m-rev-factor').value)||1.14
};
fetch('/api/config',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(payload)}).then(r=>r.json()).then(d=>alert(d.message)).catch(e=>alert(e));
}
function sendCmd(u){fetch(u,{method:'POST'}).then(r=>r.json()).catch(console.error);}
function jog(d,s){sendCmd('/api/jog/'+d+'/'+(s||1000));}
function steer(d,a){sendCmd('/api/steer/'+d+'/'+a);}
const savedES=localStorage.getItem('eSteps');if(savedES)elES.value=savedES;
elES.addEventListener('input',e=>localStorage.setItem('eSteps',e.target.value));
$('btn-up').addEventListener('click',()=>{if(isMovingF){sendCmd('/api/stop');isMovingF=false;}else{jog('F',1000000);isMovingF=true;isMovingB=false;startPos=currentY;}});
$('btn-down').addEventListener('click',()=>{if(isMovingB){sendCmd('/api/stop');isMovingB=false;}else{jog('B',1000000);isMovingB=true;isMovingF=false;startPos=currentY;}});
[['btn-left','L'],['btn-right','R']].forEach(([id,dir])=>{const b=$(id);b.onmousedown=()=>steer(dir,1);b.ontouchstart=e=>{e.preventDefault();steer(dir,1);};b.onmouseup=b.ontouchend=b.onmouseleave=()=>steer(dir,0);});
function setIfIdle(id,v){const e=$(id);if(v!==undefined&&document.activeElement!==e)e.value=v;}
function updateStatus(){
fetch('/api/status').then(r=>r.json()).then(d=>{
const b=$('state');b.innerText=d.state;b.classList.toggle('active',d.state!=='IDLE');
if(d.state==='IDLE'||d.state==='COMPLETED'){isMovingF=false;isMovingB=false;}
if(d.yaw!==undefined)$('yaw-val').innerHTML=d.yaw.toFixed(1)+'&deg;';
if(d.isHeadingLocked!==undefined){const ly=$('locked-yaw-val');if(d.isHeadingLocked){ly.innerHTML=d.lockedHeading.toFixed(1)+'&deg;';ly.style.color='#34d399';}else{ly.innerText='OFF';ly.style.color='#8b949e';}}
if(d.cleaningPattern!==undefined){curPat=d.cleaningPattern;syncPatUI(curPat);}
$('laps').innerText=(d.accumulatedWidth||0).toFixed(1)+' / '+(d.areaWidth||0).toFixed(1);
$('progress').style.width=Math.min(Math.max(d.areaWidth>0?(d.accumulatedWidth/d.areaWidth)*100:0,0),100)+'%';
if(d.robotY!==undefined)currentY=d.robotY;
setIfIdle('m-area-length',d.areaLength);setIfIdle('m-area-width',d.areaWidth);setIfIdle('m-stroke-size',d.strokeSize);
setIfIdle('m-turn-steps',d.turnSteps90);setIfIdle('eSteps',d.eSteps);setIfIdle('m-max-speed',d.maxSpeed);
setIfIdle('m-nozzle-offset',d.nozzleOffsetCm);setIfIdle('m-rev-factor',d.reverseFactor);setIfIdle('m-sweep-speed',d.maxSpeedHead);setIfIdle('m-sweep-accel',d.accelHead);
if(d.stepsToMoveHead&&document.activeElement!==elSwSt&&document.activeElement!==elSwCm){elSwSt.value=d.stepsToMoveHead;elSwCm.value=(d.stepsToMoveHead/SW_CM).toFixed(1);}
if(d.sweeperRunning!==undefined){
sweeperActive=(d.sweeperRunning===1);const sb=$('sweeper-state'),btn=$('btn-sweeper-toggle');
if(sweeperActive){sb.innerText='SWEEPING (A \u2194 B)';sb.classList.add('active');btn.innerText='STOP SWEEPER';btn.className='btn-stop';}
else{sb.innerText='STOPPED';sb.classList.remove('active');btn.innerText='START SWEEPER (A \u2194 B)';btn.className='btn-start';}
}
if(d.nozzlePos!==undefined){const ts=d.stepsToMoveHead||parseInt(elSwSt.value)||6000;$('sweeper-pos').innerText=d.nozzlePos+' / '+ts+' steps ('+(d.nozzlePos/SW_CM).toFixed(1)+' cm)';}
if(d.robotY!==undefined){
const es=parseFloat(elES.value)||100,ref=(d.state==='RUNNING'||startPos===null)?0:startPos,mc=Math.abs(d.robotY-ref)/es;
$('distanceTravelled').innerText=mc.toFixed(2)+' cm';$('pass-moved').innerText=mc.toFixed(1)+' / '+(d.areaLength||0).toFixed(1)+' cm';
}
const f=cm=>Math.abs(cm)>=1000?(cm/100).toFixed(2)+' m':cm.toFixed(2)+' cm';
if(d.measL!==undefined)$('measL').innerText=f(d.measL);if(d.measW!==undefined)$('measW').innerText=f(d.measW);if(d.measS!==undefined)$('measS').innerText=f(d.measS);
drawVisualizer(d);
}).catch(()=>{const b=$('state');b.innerText='OFFLINE';b.classList.remove('active');});
}
function drawVisualizer(d){
const c=$('viz');if(!c)return;const ctx=c.getContext('2d'),w=c.width,h=c.height,p=10,dw=w-p*2,dh=h-p*2;
ctx.clearRect(0,0,w,h);const aw=Math.max(d.areaWidth||100,1),al=Math.max(d.areaLength||100,1),ss=Math.max(d.strokeSize||10,1);
ctx.strokeStyle='rgba(255,255,255,.2)';ctx.lineWidth=1;ctx.strokeRect(p,p,dw,dh);
const ts=Math.max(Math.ceil(aw/ss),1),sw0=(ss/aw)*dw,cs=Math.floor(Math.min(d.accumulatedWidth||0,aw)/ss);
const es=parseFloat(elES?.value||100),ref=(d.state==='RUNNING'||startPos===null)?0:startPos,yr=Math.min(Math.max((d.robotY!==undefined?Math.abs(d.robotY-ref)/es:0)/al,0),1);
for(let i=0;i<ts;i++){
const sx=p+i*sw0,sw=Math.min(sw0,p+dw-sx);
if(i<cs){ctx.fillStyle='rgba(46,160,67,.4)';ctx.fillRect(sx,p,sw,dh);}
else if(i===cs&&d.state==='RUNNING'){ctx.fillStyle='rgba(88,166,255,.18)';ctx.fillRect(sx,p,sw,dh);const fh=yr*dh,fy=(i%2===0)?p:(p+dh-fh);ctx.fillStyle='rgba(46,160,67,.38)';ctx.fillRect(sx,fy,sw,fh);}
ctx.strokeStyle='rgba(255,255,255,.08)';ctx.strokeRect(sx,p,sw,dh);
}
ctx.beginPath();ctx.strokeStyle='rgba(88,166,255,.4)';ctx.setLineDash([3,3]);
for(let i=0;i<ts;i++){const cx=p+(i+.5)*sw0;if(cx>p+dw)break;if(i%2===0){ctx.moveTo(cx,p);ctx.lineTo(cx,p+dh);}else{ctx.moveTo(cx,p+dh);ctx.lineTo(cx,p);}}
ctx.stroke();ctx.setLineDash([]);
const cx=Math.min(p+(cs+.5)*sw0,p+dw),cy=(cs%2===0)?(p+yr*dh):(p+(1-yr)*dh);
ctx.fillStyle='#58a6ff';ctx.shadowColor='#58a6ff';ctx.shadowBlur=8;ctx.beginPath();ctx.arc(cx,cy,5,0,Math.PI*2);ctx.fill();ctx.shadowBlur=0;
}
setInterval(updateStatus,1000);updateStatus();
</script></body></html>)rawliteral";
