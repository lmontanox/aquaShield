const fs = require('fs');

let inoPath = 'C:/devWorkspace/arduino/water-pressure-workspace/arduino/water_pressure/water_pressure.ino';
let jsPath = 'C:/devWorkspace/arduino/water-pressure-workspace/client/src/main.js';

let ino = fs.readFileSync(inoPath, 'utf8');
let js = fs.readFileSync(jsPath, 'utf8');

// 1. RobotConfig Struct
ino = ino.replace(/struct RobotConfig \{[\s\S]*?\};/, `struct RobotConfig {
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
};`);

// 2. Variables
ino = ino.replace(/enum RobotState \{ IDLE, SWEEPING, STEPPING, COMPLETED \};[\s\S]*?volatile int headLaps = 0;/, `enum RobotState { IDLE, M_FWD_1, TURN_R_1, M_STRK_1, TURN_R_2, M_FWD_2, TURN_L_1, M_STRK_2, TURN_L_2, COMPLETED };
volatile RobotState robotState = IDLE;
volatile bool autoRunning = false;
volatile float accumulatedWidth = 0.0;
volatile int headLaps = 0; // Keeping headLaps to avoid breaking other references just in case`);

// 3. Process State
let oldProcess = `void processRobotState() {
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
}`;

let newProcess = `void processRobotState() {
  if (autoRunning) {
    digitalWrite(ENABLE_PIN, LOW);

    if (accumulatedWidth >= config.areaWidth) {
      autoRunning = false;
      robotState = COMPLETED;
      digitalWrite(ENABLE_PIN, HIGH);
      Serial.println("TELEMETRY: Target area reached. Run completed.");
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
}`;
ino = ino.replace(oldProcess, newProcess);

// Handle "RBT2" to "RBT3" migrations and setup default variables
ino = ino.replace(/"RBT2"/g, '"RBT3"');
ino = ino.replace(/"RBT1"/g, '"RBT2"'); // Let RBT1 migrate to RBT2 first... wait, just let all be RBT3

let oldDefaults = `config.targetLaps = 206;
    config.stepsToMoveHead = 19000;
    config.stepsToMove = 4000;`;
let newDefaults = `config.areaLength = 100.0;
    config.areaWidth = 100.0;
    config.strokeSize = 10.0;
    config.eSteps = 100.0;
    config.turnSteps90 = 800;
    config.stepsToMoveHead = 19000;`;
ino = ino.replace(new RegExp(oldDefaults.replace(/[.*+?^\${}()|[\\]\\\\]/g, '\\\\$&'), 'g'), newDefaults);

let oldApply = `  if (config.targetLaps <= 0) config.targetLaps = 206;
  if (config.stepsToMoveHead <= 0) config.stepsToMoveHead = 19000;
  if (config.stepsToMove <= 0) config.stepsToMove = 4000;`;
let newApply = `  if (config.areaLength <= 0) config.areaLength = 100.0;
  if (config.areaWidth <= 0) config.areaWidth = 100.0;
  if (config.strokeSize <= 0) config.strokeSize = 10.0;
  if (config.eSteps <= 0) config.eSteps = 100.0;
  if (config.turnSteps90 <= 0) config.turnSteps90 = 800;
  if (config.stepsToMoveHead <= 0) config.stepsToMoveHead = 19000;`;
ino = ino.replace(oldApply, newApply);

// Serial Handle CONFIG
ino = ino.replace(/else if \(input\.startsWith\("CONFIG:"\)\) \{[\s\S]*?else \{\s*Serial\.println\("ERROR: Invalid CONFIG format\."\);\s*\}\s*\}/, `else if (input.startsWith("CONFIG:")) {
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
    }`);

// Start/Reset
ino = ino.replace(/if \(robotState == COMPLETED\) \{[\s\S]*?headLaps = 0;[\s\S]*?\}/, `if (robotState == COMPLETED) {
        accumulatedWidth = 0.0;
      }`);
ino = ino.replace(/else if \(input\.equals\("RESET_LAPS"\)\) \{[\s\S]*?headLaps = 0;[\s\S]*?Serial\.println\("SUCCESS: Laps reset to 0\."\);[\s\S]*?\}/, `else if (input.equals("RESET_LAPS")) {
      accumulatedWidth = 0.0;
      Serial.println("SUCCESS: Area reset to 0.");
    }`);

// HTTP API POST /api/start, POST /api/reset_laps
ino = ino.replace(/if \(robotState == COMPLETED\) headLaps = 0;/, `if (robotState == COMPLETED) accumulatedWidth = 0.0;`);
ino = ino.replace(/headLaps = 0;\s*client\.println\("HTTP\/1\.1 200 OK"\);/g, `accumulatedWidth = 0.0;
                  client.println("HTTP/1.1 200 OK");`);
ino = ino.replace(/client\.println\("\{"status":"ok","message":"Laps Reset"\}"\);/, `client.println("{\\"status\\":\\"ok\\",\\"message\\":\\"Area Reset\\"}");`);

// HTTP API POST /api/config
ino = ino.replace(/int targetLaps = -1;[\s\S]*?if \(forceAP >= 0\) config\.forceAP = \(forceAP == 1\);/, `float areaLength = -1;
                  float areaWidth = -1;
                  float strokeSize = -1;
                  float eSteps = -1;
                  long turnSteps90 = -1;
                  long stepsToMoveHead = -1;
                  float maxSpeed = -1;
                  float maxSpeedHead = -1;
                  int forceAP = -1;
                  
                  int idx = body.indexOf("\\"areaLength\\":");
                  if (idx >= 0) areaLength = body.substring(idx + 13, body.indexOf(',', idx)).toFloat();
                  
                  idx = body.indexOf("\\"areaWidth\\":");
                  if (idx >= 0) areaWidth = body.substring(idx + 12, body.indexOf(',', idx)).toFloat();

                  idx = body.indexOf("\\"strokeSize\\":");
                  if (idx >= 0) strokeSize = body.substring(idx + 13, body.indexOf(',', idx)).toFloat();

                  idx = body.indexOf("\\"eSteps\\":");
                  if (idx >= 0) eSteps = body.substring(idx + 9, body.indexOf(',', idx)).toFloat();

                  idx = body.indexOf("\\"turnSteps90\\":");
                  if (idx >= 0) turnSteps90 = body.substring(idx + 14, body.indexOf(',', idx)).toInt();

                  idx = body.indexOf("\\"stepsToMoveHead\\":");
                  if (idx >= 0) stepsToMoveHead = body.substring(idx + 18, body.indexOf(',', idx)).toInt();
                  
                  idx = body.indexOf("\\"maxSpeed\\":");
                  if (idx >= 0) maxSpeed = body.substring(idx + 11, body.indexOf(',', idx)).toFloat();
                  
                  idx = body.indexOf("\\"maxSpeedHead\\":");
                  if (idx >= 0) maxSpeedHead = body.substring(idx + 15, body.indexOf(',', idx)).toFloat();
                  
                  idx = body.indexOf("\\"forceAP\\":");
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
                  if (forceAP >= 0) config.forceAP = (forceAP == 1);`);

// JSON status packet
ino = ino.replace(/"\{\\"state\\":\\"%s\\",\\"headLaps\\":%d,\\"targetLaps\\":%d,\\"nozzlePos\\":%ld,\\"robotX\\":%ld,\\"robotY\\":%ld,\\"stepsToMoveHead\\":%ld,\\"stepsToMove\\":%ld,\\"maxSpeed\\":%\.1f,\\"maxSpeedHead\\":%\.1f,\\"wifi_status\\":%d,\\"ip_address\\":\\"%s\\",\\"ssid\\":\\"%s\\",\\"rssi\\":%d,\\"forceAP\\":%d\}"/, 
`"{\\"state\\":\\"%s\\",\\"accumulatedWidth\\":%.2f,\\"areaWidth\\":%.2f,\\"areaLength\\":%.2f,\\"strokeSize\\":%.2f,\\"eSteps\\":%.2f,\\"turnSteps90\\":%ld,\\"nozzlePos\\":%ld,\\"robotX\\":%ld,\\"robotY\\":%ld,\\"stepsToMoveHead\\":%ld,\\"maxSpeed\\":%.1f,\\"maxSpeedHead\\":%.1f,\\"wifi_status\\":%d,\\"ip_address\\":\\"%s\\",\\"ssid\\":\\"%s\\",\\"rssi\\":%d,\\"forceAP\\":%d}"`);

ino = ino.replace(/stateStr, headLaps, config\.targetLaps, 0L, stepperY\.currentPosition\(\), stepperZ\.currentPosition\(\),\s*config\.stepsToMoveHead, config\.stepsToMove, config\.maxSpeed, config\.maxSpeedHead, wifiStatus, ipStr, currentSSID, rssi, config\.forceAP \? 1 : 0/, 
`stateStr, accumulatedWidth, config.areaWidth, config.areaLength, config.strokeSize, config.eSteps, config.turnSteps90, 0L, stepperY.currentPosition(), stepperZ.currentPosition(),
    config.stepsToMoveHead, config.maxSpeed, config.maxSpeedHead, wifiStatus, ipStr, currentSSID, rssi, config.forceAP ? 1 : 0`);

// Update embedded HTML
ino = ino.replace(/<span>Laps Counter:<\/span><span id="laps">0 \/ 0<\/span>/, `<span>Area Covered:</span><span id="laps">0.0 / 0.0</span>`);
ino = ino.replace(/document\.getElementById\('laps'\)\.innerText = d\.headLaps \+ ' \/ ' \+ d\.targetLaps;/, `document.getElementById('laps').innerText = (d.accumulatedWidth || 0).toFixed(1) + ' / ' + (d.areaWidth || 0).toFixed(1);`);
ino = ino.replace(/const pct = d\.targetLaps > 0 \? \(d\.headLaps \/ d\.targetLaps\) \* 100 : 0;/, `const pct = d.areaWidth > 0 ? (d.accumulatedWidth / d.areaWidth) * 100 : 0;`);


// js changes
js = js.replace(/headLaps: 0,\s*targetLaps: 206,\s*nozzlePos: 0,\s*robotX: 0,\s*robotY: 0,\s*stepsToMoveHead: 19000,\s*stepsToMove: 4000,/, `accumulatedWidth: 0.0,
  areaWidth: 100.0,
  areaLength: 100.0,
  strokeSize: 10.0,
  eSteps: 100.0,
  turnSteps90: 800,
  nozzlePos: 0,
  robotX: 0,
  robotY: 0,
  stepsToMoveHead: 19000,`);

js = js.replace(/<div class="form-group" style="margin-bottom: 0;">\s*<label for="cfg-laps">Target Laps<\/label>\s*<input type="text" id="cfg-laps" style="padding-left:14px;" value="206">\s*<\/div>/, `<div class="form-group" style="margin-bottom: 0;">
          <label for="cfg-area-length">Area Length (cm)</label>
          <input type="text" id="cfg-area-length" style="padding-left:14px;" value="100.0">
        </div>
        <div class="form-group" style="margin-bottom: 0;">
          <label for="cfg-area-width">Area Width (cm)</label>
          <input type="text" id="cfg-area-width" style="padding-left:14px;" value="100.0">
        </div>`);
js = js.replace(/<div class="form-group" style="margin-bottom: 0;">\s*<label for="cfg-step-distance">Step Size \(steps\)<\/label>\s*<input type="text" id="cfg-step-distance" style="padding-left:14px;" value="4000">\s*<\/div>/, `<div class="form-group" style="margin-bottom: 0;">
          <label for="cfg-stroke-size">Stroke Size (cm)</label>
          <input type="text" id="cfg-stroke-size" style="padding-left:14px;" value="10.0">
        </div>
        <div class="form-group" style="margin-bottom: 0;">
          <label for="cfg-turn-steps">90-Degree Turn Steps</label>
          <input type="text" id="cfg-turn-steps" style="padding-left:14px;" value="800">
        </div>`);

js = js.replace(/const elCfgLaps = document\.querySelector\('#cfg-laps'\);/, `const elCfgAreaLength = document.querySelector('#cfg-area-length');
const elCfgAreaWidth = document.querySelector('#cfg-area-width');`);
js = js.replace(/const elCfgStepDistance = document\.querySelector\('#cfg-step-distance'\);/, `const elCfgStrokeSize = document.querySelector('#cfg-stroke-size');
const elCfgTurnSteps = document.querySelector('#cfg-turn-steps');`);

js = js.replace(/<span>Laps Completed<\/span>\s*<span id="laps-counter-text">0 \/ 206<\/span>/, `<span>Area Covered</span>\n            <span id="laps-counter-text">0.0 / 100.0</span>`);
js = js.replace(/const targetLaps = parseInt\(elCfgLaps\.value\);\s*const stepsToMoveHead = parseInt\(elCfgNozzleRange\.value\);\s*const stepsToMove = parseInt\(elCfgStepDistance\.value\);/, `const areaLength = parseFloat(elCfgAreaLength.value);
  const areaWidth = parseFloat(elCfgAreaWidth.value);
  const strokeSize = parseFloat(elCfgStrokeSize.value);
  const eSteps = parseFloat(document.querySelector('#e-steps-input').value) || 100.0;
  const turnSteps90 = parseInt(elCfgTurnSteps.value);
  const stepsToMoveHead = parseInt(elCfgNozzleRange.value);`);

js = js.replace(/const configData = \{ targetLaps, stepsToMoveHead, stepsToMove, maxSpeed, maxSpeedHead, forceAP \};/, `const configData = { areaLength, areaWidth, strokeSize, eSteps, turnSteps90, stepsToMoveHead, maxSpeed, maxSpeedHead, forceAP };`);
js = js.replace(/if \(isNaN\(targetLaps\) \|\| isNaN\(stepsToMoveHead\) \|\| isNaN\(stepsToMove\) \|\| isNaN\(maxSpeed\) \|\| isNaN\(maxSpeedHead\)\) \{/, `if (isNaN(areaLength) || isNaN(areaWidth) || isNaN(strokeSize) || isNaN(turnSteps90) || isNaN(stepsToMoveHead) || isNaN(maxSpeed) || isNaN(maxSpeedHead)) {`);

js = js.replace(/state\.headLaps = data\.headLaps \|\| 0;\s*state\.targetLaps = data\.targetLaps \|\| 206;/, `state.accumulatedWidth = data.accumulatedWidth || 0;
  state.areaWidth = data.areaWidth || 100.0;
  state.areaLength = data.areaLength || 100.0;
  state.strokeSize = data.strokeSize || 10.0;
  state.eSteps = data.eSteps || 100.0;
  state.turnSteps90 = data.turnSteps90 || 800;`);
js = js.replace(/state\.stepsToMove = data\.stepsToMove \|\| 4000;/, ``);
js = js.replace(/if \(document\.activeElement !== elCfgLaps\) elCfgLaps\.value = state\.targetLaps;/, `if (document.activeElement !== elCfgAreaLength) elCfgAreaLength.value = state.areaLength;
    if (document.activeElement !== elCfgAreaWidth) elCfgAreaWidth.value = state.areaWidth;`);
js = js.replace(/if \(document\.activeElement !== elCfgStepDistance\) elCfgStepDistance\.value = state\.stepsToMove;/, `if (document.activeElement !== elCfgStrokeSize) elCfgStrokeSize.value = state.strokeSize;
    if (document.activeElement !== elCfgTurnSteps) elCfgTurnSteps.value = state.turnSteps90;
    if (document.activeElement !== document.querySelector('#e-steps-input')) document.querySelector('#e-steps-input').value = state.eSteps;`);

js = js.replace(/elLapsCounterText\.textContent = \`\$\{state\.headLaps\} \/ \$\{state\.targetLaps\}\`;/, `elLapsCounterText.textContent = \`\$\{state.accumulatedWidth.toFixed(1)\} / \$\{state.areaWidth.toFixed(1)\}\`;`);
js = js.replace(/const progressPct = Math\.min\(Math\.max\(\(state\.headLaps \/ state\.targetLaps\) \* 100, 0\), 100\);/, `const progressPct = state.areaWidth > 0 ? Math.min(Math.max((state.accumulatedWidth / state.areaWidth) * 100, 0), 100) : 0;`);

js = js.replace(/const configInputs = \[elCfgLaps, elCfgNozzleRange, elCfgStepDistance, elCfgSpeed, elCfgNozzleSpeed, elCfgForceAP\];/, `const configInputs = [elCfgAreaLength, elCfgAreaWidth, elCfgStrokeSize, elCfgTurnSteps, elCfgNozzleRange, elCfgSpeed, elCfgNozzleSpeed, elCfgForceAP, document.querySelector('#e-steps-input')];`);


fs.writeFileSync(inoPath, ino);
fs.writeFileSync(jsPath, js);
console.log('done!');
