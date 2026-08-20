import re
import os

ino_path = r"C:\devWorkspace\arduino\water-pressure-workspace\arduino\water_pressure\water_pressure.ino"
with open(ino_path, "r", encoding="utf-8") as f:
    ino_content = f.read()

# 1. Update RobotConfig struct
old_struct = """struct RobotConfig {
  char ssid[33];
  char password[65];
  char magic[5]; // Now uses "RBT2" to avoid structural collisions
  
  // Motor parameters
  int targetLaps;
  long stepsToMoveHead;
  long stepsToMove;
  float maxSpeed;
  float acceleration;
  float maxSpeedHead;
  float accelerationHead;

  // Wi-Fi Mode Preference
  bool forceAP;
};"""

new_struct = """struct RobotConfig {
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
};"""
ino_content = ino_content.replace(old_struct, new_struct)

# 2. Update globals
old_globals = """volatile RobotState robotState = IDLE;
volatile bool autoRunning = false;
volatile int headLaps = 0;"""

new_globals = """enum SweepState { S_IDLE, S_FWD1, S_TURN_R1, S_STRK1, S_TURN_R2, S_FWD2, S_TURN_L1, S_STRK2, S_TURN_L2, S_DONE };
volatile SweepState sweepState = S_IDLE;
volatile bool autoRunning = false;
volatile float accumulatedWidth = 0.0;"""
ino_content = ino_content.replace(old_globals, new_globals)

# Wait, enum RobotState already exists: `enum RobotState { IDLE, SWEEPING, STEPPING, COMPLETED };`
# Let's replace the whole block.
old_block = """enum RobotState { IDLE, SWEEPING, STEPPING, COMPLETED };
volatile RobotState robotState = IDLE;
volatile bool autoRunning = false;
volatile int headLaps = 0;"""

new_block = """enum RobotState { IDLE, M_FWD_1, TURN_R_1, M_STRK_1, TURN_R_2, M_FWD_2, TURN_L_1, M_STRK_2, TURN_L_2, COMPLETED };
volatile RobotState robotState = IDLE;
volatile bool autoRunning = false;
volatile float accumulatedWidth = 0.0;"""
ino_content = ino_content.replace(old_block, new_block)

# Fix EEPROM migration
ino_content = ino_content.replace('"RBT2"', '"RBT3"')
ino_content = ino_content.replace('config.targetLaps = 206;\n    config.stepsToMoveHead = 19000;\n    config.stepsToMove = 4000;', 'config.areaLength = 100.0;\n    config.areaWidth = 100.0;\n    config.strokeSize = 10.0;\n    config.eSteps = 100.0;\n    config.turnSteps90 = 800;\n    config.stepsToMoveHead = 19000;')

# Replace applyMotorSettings checks
old_apply = """  if (config.targetLaps <= 0) config.targetLaps = 206;
  if (config.stepsToMoveHead <= 0) config.stepsToMoveHead = 19000;
  if (config.stepsToMove <= 0) config.stepsToMove = 4000;"""
new_apply = """  if (config.areaLength <= 0) config.areaLength = 100.0;
  if (config.areaWidth <= 0) config.areaWidth = 100.0;
  if (config.strokeSize <= 0) config.strokeSize = 10.0;
  if (config.eSteps <= 0) config.eSteps = 100.0;
  if (config.turnSteps90 <= 0) config.turnSteps90 = 800;
  if (config.stepsToMoveHead <= 0) config.stepsToMoveHead = 19000;"""
ino_content = ino_content.replace(old_apply, new_apply)

# Replace processRobotState
old_process = """void processRobotState() {
  if (autoRunning) {
    // Enable motor drivers
    digitalWrite(ENABLE_PIN, LOW);

    // Verify lap limit
    if (headLaps >= config.targetLaps) {
      autoRunning = false;
      robotState = COMPLETED;
      digitalWrite(ENABLE_PIN, HIGH); // Disable motors
      Serial.println("TELEMETRY: Target laps reached. Run completed.");
      return;
    }

    if (robotState == IDLE) {
      // Setup forward step for locomotion rollers Y and Z (at full speed)
      setSteeringSpeeds(1.0, 1.0);
      steeringActive = false; // Cancel any active manual steering nudge
      stepperY.setCurrentPosition(0);
      stepperZ.setCurrentPosition(0);
      stepperY.moveTo(config.stepsToMove);
      stepperZ.moveTo(-config.stepsToMove);
      robotState = STEPPING;
    } 
    else if (robotState == STEPPING) {
      // Wait for both locomotion motors Y and Z to finish their forward step
      if (stepperY.distanceToGo() == 0 && stepperZ.distanceToGo() == 0) {
        headLaps++;
        // Step finished! Go back to IDLE to start next lap/step
        robotState = IDLE;
      }
    }
  } else {
    // If not running automatically, check if there are manual/jog movements pending
    if (stepperY.distanceToGo() == 0 && stepperZ.distanceToGo() == 0) {
      // No manual jog and not autorunning: disable steppers to prevent overheating
      digitalWrite(ENABLE_PIN, HIGH);
    }
  }
}"""

new_process = """void processRobotState() {
  if (autoRunning) {
    digitalWrite(ENABLE_PIN, LOW);

    if (accumulatedWidth >= config.areaWidth) {
      autoRunning = false;
      robotState = COMPLETED;
      digitalWrite(ENABLE_PIN, HIGH);
      Serial.println("TELEMETRY: Area covered. Run completed.");
      return;
    }

    if (stepperY.distanceToGo() == 0 && stepperZ.distanceToGo() == 0) {
      setSteeringSpeeds(1.0, 1.0);
      steeringActive = false;
      stepperY.setCurrentPosition(0);
      stepperZ.setCurrentPosition(0);
      
      long fwdSteps = (long)(config.areaLength * config.eSteps);
      long strokeSteps = (long)(config.strokeSize * config.eSteps);

      switch (robotState) {
        case IDLE:
        case TURN_L_2:
          stepperY.moveTo(fwdSteps);
          stepperZ.moveTo(-fwdSteps);
          robotState = M_FWD_1;
          break;
        case M_FWD_1:
          setSteeringSpeeds(0.5, 0.5);
          stepperY.moveTo(config.turnSteps90);
          stepperZ.moveTo(config.turnSteps90);
          robotState = TURN_R_1;
          break;
        case TURN_R_1:
          stepperY.moveTo(strokeSteps);
          stepperZ.moveTo(-strokeSteps);
          accumulatedWidth += config.strokeSize;
          robotState = M_STRK_1;
          break;
        case M_STRK_1:
          setSteeringSpeeds(0.5, 0.5);
          stepperY.moveTo(config.turnSteps90);
          stepperZ.moveTo(config.turnSteps90);
          robotState = TURN_R_2;
          break;
        case TURN_R_2:
          stepperY.moveTo(fwdSteps);
          stepperZ.moveTo(-fwdSteps);
          robotState = M_FWD_2;
          break;
        case M_FWD_2:
          setSteeringSpeeds(0.5, 0.5);
          stepperY.moveTo(-config.turnSteps90);
          stepperZ.moveTo(-config.turnSteps90);
          robotState = TURN_L_1;
          break;
        case TURN_L_1:
          stepperY.moveTo(strokeSteps);
          stepperZ.moveTo(-strokeSteps);
          accumulatedWidth += config.strokeSize;
          robotState = M_STRK_2;
          break;
        case M_STRK_2:
          setSteeringSpeeds(0.5, 0.5);
          stepperY.moveTo(-config.turnSteps90);
          stepperZ.moveTo(-config.turnSteps90);
          robotState = TURN_L_2;
          break;
        default:
          break;
      }
    }
  } else {
    if (stepperY.distanceToGo() == 0 && stepperZ.distanceToGo() == 0) {
      digitalWrite(ENABLE_PIN, HIGH);
    }
  }
}"""
ino_content = ino_content.replace(old_process, new_process)

# Update Start command to reset accumulatedWidth
ino_content = ino_content.replace("if (robotState == COMPLETED) {\n        headLaps = 0;\n      }", "if (robotState == COMPLETED) {\n        accumulatedWidth = 0.0;\n      }")
ino_content = ino_content.replace("headLaps = 0;\n      robotState = IDLE;\n      Serial.println(\"SUCCESS: Auto sequence started.\");", "accumulatedWidth = 0.0;\n      robotState = IDLE;\n      Serial.println(\"SUCCESS: Auto sequence started.\");")
ino_content = ino_content.replace("else if (input.equals(\"RESET_LAPS\")) {\n      headLaps = 0;\n      Serial.println(\"SUCCESS: Laps reset to 0.\");\n    }", "else if (input.equals(\"RESET_LAPS\")) {\n      accumulatedWidth = 0.0;\n      Serial.println(\"SUCCESS: Area reset to 0.\");\n    }")

# Update CONFIG command parsing
# Old: CONFIG:targetLaps:stepsToMoveHead:stepsToMove:maxSpeed:maxSpeedHead:forceAP
# New: CONFIG:areaLength:areaWidth:strokeSize:eSteps:turnSteps90:stepsToMoveHead:maxSpeed:maxSpeedHead:forceAP
import re

old_config_handler = """    else if (input.startsWith("CONFIG:")) {
      // Format: CONFIG:targetLaps:stepsToMoveHead:stepsToMove:maxSpeed:maxSpeedHead:forceAP
      // E.g.: CONFIG:200:19000:4000:4000:5000:0
      int p1 = input.indexOf(':', 7);
      int p2 = input.indexOf(':', p1 + 1);
      int p3 = input.indexOf(':', p2 + 1);
      int p4 = input.indexOf(':', p3 + 1);
      int p5 = input.indexOf(':', p4 + 1);
 
      if (p1 > 0 && p2 > 0 && p3 > 0 && p4 > 0) {
        config.targetLaps = input.substring(7, p1).toInt();
        config.stepsToMoveHead = input.substring(p1 + 1, p2).toInt();
        config.stepsToMove = input.substring(p2 + 1, p3).toInt();
        config.maxSpeed = input.substring(p3 + 1, p4).toFloat();
        
        if (p4 > 0) {
          if (p5 > 0) {
            config.maxSpeedHead = input.substring(p4 + 1, p5).toFloat();
            config.forceAP = (input.substring(p5 + 1).toInt() == 1);
          } else {
            config.maxSpeedHead = input.substring(p4 + 1).toFloat();
          }
        }
 
        saveConfig();
        Serial.println("SUCCESS: Configuration updated.");
      } else {
        Serial.println("ERROR: Invalid CONFIG format.");
      }
    }"""

new_config_handler = """    else if (input.startsWith("CONFIG:")) {
      // Format: CONFIG:areaLength:areaWidth:strokeSize:eSteps:turnSteps90:stepsToMoveHead:maxSpeed:maxSpeedHead:forceAP
      int p[9];
      p[0] = input.indexOf(':', 7);
      for(int i=1; i<9; i++) {
        p[i] = input.indexOf(':', p[i-1] + 1);
      }
      
      if (p[0] > 0) {
        config.areaLength = input.substring(7, p[0]).toFloat();
        config.areaWidth = input.substring(p[0]+1, p[1]>0?p[1]:input.length()).toFloat();
        if(p[1]>0) config.strokeSize = input.substring(p[1]+1, p[2]>0?p[2]:input.length()).toFloat();
        if(p[2]>0) config.eSteps = input.substring(p[2]+1, p[3]>0?p[3]:input.length()).toFloat();
        if(p[3]>0) config.turnSteps90 = input.substring(p[3]+1, p[4]>0?p[4]:input.length()).toInt();
        if(p[4]>0) config.stepsToMoveHead = input.substring(p[4]+1, p[5]>0?p[5]:input.length()).toInt();
        if(p[5]>0) config.maxSpeed = input.substring(p[5]+1, p[6]>0?p[6]:input.length()).toFloat();
        if(p[6]>0) config.maxSpeedHead = input.substring(p[6]+1, p[7]>0?p[7]:input.length()).toFloat();
        if(p[7]>0) config.forceAP = (input.substring(p[7]+1).toInt() == 1);
        
        saveConfig();
        Serial.println("SUCCESS: Configuration updated.");
      } else {
        Serial.println("ERROR: Invalid CONFIG format.");
      }
    }"""
ino_content = ino_content.replace(old_config_handler, new_config_handler)

# Update sendJsonStatus and printJsonStatus
ino_content = ino_content.replace('"targetLaps":' + String(config.targetLaps), '"areaLength":' + String(config.areaLength) + ',"areaWidth":' + String(config.areaWidth) + ',"strokeSize":' + String(config.strokeSize) + ',"eSteps":' + String(config.eSteps) + ',"turnSteps90":' + String(config.turnSteps90))
ino_content = ino_content.replace('\"targetLaps\":', '\"areaLength\":') # Need a better regex or replace

with open(ino_path, "w", encoding="utf-8") as f:
    f.write(ino_content)

print("ino updated")
