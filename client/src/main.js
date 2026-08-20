import './style.css';

// Dashboard State
const state = {
  mode: 'serial', // 'serial' or 'wifi-direct'
  serverConnected: false,
  arduinoConnected: false,
  portName: null,
  
  // Telemetry status
  robotState: 'IDLE',
  accumulatedWidth: 0.0,
  areaWidth: 100.0,
  areaLength: 100.0,
  strokeSize: 10.0,
  eSteps: 100.0,
  turnSteps90: 800,
  nozzlePos: 0,
  robotX: 0,
  robotY: 0,
  stepsToMoveHead: 19000,
  maxSpeed: 4000.0,
  maxSpeedHead: 5000.0,
  forceAP: false,
  hasUnsavedChanges: false,
  lastSaveTime: 0,
  
  // Wi-Fi
  wifi_status: 6, // WL_DISCONNECTED
  ip_address: '0.0.0.0',
  ssid: '',
  rssi: 0,
  
  // UI Helper
  isMovingForward: false,
  isMovingBackward: false,
  startPos: null,
  jogStepSize: 1000,
  availablePorts: [],
  wifiDirectIp: '',
  wifiDirectPolling: null
};

// DOM Structure Injection
document.querySelector('#app').innerHTML = `
  <header>
    <div class="brand">
      <svg class="brand-icon" xmlns="http://www.w3.org/2000/svg" fill="none" viewBox="0 0 24 24" stroke="currentColor" stroke-width="2">
        <path stroke-linecap="round" stroke-linejoin="round" d="M10.325 4.317c.426-1.756 2.924-1.756 3.35 0a1.724 1.724 0 002.573 1.066c1.543-.94 3.31.826 2.37 2.37a1.724 1.724 0 001.065 2.572c1.756.426 1.756 2.924 0 3.35a1.724 1.724 0 00-1.066 2.573c.94 1.543-.826 3.31-2.37 2.37a1.724 1.724 0 00-2.572 1.065c-.426 1.756-2.924 1.756-3.35 0a1.724 1.724 0 00-2.573-1.066c-1.543.94-3.31-.826-2.37-2.37a1.724 1.724 0 00-1.065-2.572c-1.756-.426-1.756-2.924 0-3.35a1.724 1.724 0 001.066-2.573c-.94-1.543.826-3.31 2.37-2.37.996.608 2.296.07 2.572-1.065z" />
        <path stroke-linecap="round" stroke-linejoin="round" d="M15 12a3 3 0 11-6 0 3 3 0 016 0z" />
      </svg>
      <div>
        <h1>AQUASHIELD R4</h1>
        <p>Robot Roller & Nozzle Telemetry Control</p>
      </div>
    </div>
    <div class="header-status">
      <div class="mode-selector">
        <button id="btn-mode-serial" class="mode-btn active">USB Serial Bridge</button>
        <button id="btn-mode-wifi" class="mode-btn">Wi-Fi Direct</button>
      </div>
      <div class="server-badge">
        <span id="server-status-dot" class="status-dot"></span>
        <span id="server-status-text">Server Offline</span>
      </div>
    </div>
  </header>

  <main class="dashboard-grid">
    <!-- Status & Telemetry Card -->
    <section class="glass-card gauge-card">
      <h2>
        <svg class="card-icon" xmlns="http://www.w3.org/2000/svg" fill="none" viewBox="0 0 24 24" stroke="currentColor" stroke-width="2">
          <path stroke-linecap="round" stroke-linejoin="round" d="M9 19v-6a2 2 0 00-2-2H5a2 2 0 00-2 2v6a2 2 0 002 2h2a2 2 0 002-2zm0 0V9a2 2 0 012-2h2a2 2 0 012 2v10m-6 0a2 2 0 002 2h2a2 2 0 002-2m0 0V5a2 2 0 012-2h2a2 2 0 012 2v14a2 2 0 002 2h2a2 2 0 002-2z" />
        </svg>
        Robot Status & Progress
      </h2>
      <div class="gauge-container" style="padding: 0.5rem 0;">
        <div style="text-align: center; margin-bottom: 1.5rem;">
          <span class="info-label" style="font-size: 0.8rem;">Current State</span>
          <div id="robot-state-badge" style="font-family: var(--font-heading); font-size: 2.2rem; font-weight: 800; color: var(--accent-cyan); text-transform: uppercase;">IDLE</div>
        </div>
        
        <!-- Laps Progress Bar -->
        <div style="width: 100%; padding: 0 10px; margin-bottom: 1.5rem;">
          <div style="display: flex; justify-content: space-between; font-size: 0.85rem; font-weight: 600; color: var(--text-secondary); margin-bottom: 6px;">
            <span>Area Covered</span>
            <span id="laps-counter-text">0.0 / 100.0</span>
          </div>
          <div style="width: 100%; height: 10px; background: rgba(255,255,255,0.06); border-radius: 5px; overflow: hidden; border: 1px solid var(--card-border);">
            <div id="laps-progress-bar" style="width: 0%; height: 100%; background: linear-gradient(to right, var(--accent-cyan), var(--accent-emerald)); transition: width 0.3s ease;"></div>
          </div>
        </div>

        <!-- Real-Time Path Graphic Visualizer -->
        <div style="width: 100%; margin: 1rem 0; text-align: center;">
          <span class="info-label" style="font-size: 0.75rem; display: block; margin-bottom: 6px;">Live Coverage Visualizer</span>
          <canvas id="visualizer-canvas" width="280" height="150" style="border: 1px solid rgba(255,255,255,0.1); border-radius: 8px; background: rgba(0,0,0,0.3); width: 100%; height: auto; display: block;"></canvas>
        </div>

        <!-- Real-Time Axis Coordinates -->
        <div style="width: 100%; display: grid; grid-template-columns: repeat(2, 1fr); gap: 10px; text-align: center;">
          <div class="info-item">
            <div class="info-label">X Axis Position</div>
            <div id="coord-x" class="info-value" style="font-family: var(--font-mono); color: var(--text-primary);">0</div>
          </div>
          <div class="info-item">
            <div class="info-label">Y Axis Position</div>
            <div id="coord-y" class="info-value" style="font-family: var(--font-mono); color: var(--text-primary);">0</div>
          </div>
        </div>
      </div>
    </section>

    <!-- Sequence & Operation Controls -->
    <section class="glass-card operations-card">
      <h2>
        <svg class="card-icon" xmlns="http://www.w3.org/2000/svg" fill="none" viewBox="0 0 24 24" stroke="currentColor" stroke-width="2">
          <path stroke-linecap="round" stroke-linejoin="round" d="M14.752 11.168l-3.197-2.132A1 1 0 0010 9.87v4.263a1 1 0 001.555.832l3.197-2.132a1 1 0 000-1.664z" />
          <path stroke-linecap="round" stroke-linejoin="round" d="M21 12a9 9 0 11-18 0 9 9 0 0118 0z" />
        </svg>
        Sequence Control
      </h2>
      <div style="display: flex; flex-direction: column; gap: 14px; height: calc(100% - 40px); justify-content: center; padding: 1rem 0;">
        <button id="btn-start" class="btn btn-primary" style="background: var(--accent-emerald); color: #0b0f19; font-size: 1.1rem; padding: 14px; box-shadow: 0 0 12px rgba(16, 185, 129, 0.2);" disabled>
          <svg style="width: 20px; height: 20px;" fill="none" viewBox="0 0 24 24" stroke="currentColor" stroke-width="2"><path stroke-linecap="round" stroke-linejoin="round" d="M14.752 11.168l-3.197-2.132A1 1 0 0010 9.87v4.263a1 1 0 001.555.832l3.197-2.132a1 1 0 000-1.664z" /></svg>
          START SEQUENCE
        </button>
        <button id="btn-stop" class="btn btn-danger" style="font-size: 1.1rem; padding: 14px; box-shadow: 0 0 12px rgba(239, 68, 68, 0.2);" disabled>
          <svg style="width: 20px; height: 20px;" fill="none" viewBox="0 0 24 24" stroke="currentColor" stroke-width="2"><path stroke-linecap="round" stroke-linejoin="round" d="M21 12a9 9 0 11-18 0 9 9 0 0118 0z" /><path stroke-linecap="round" stroke-linejoin="round" d="M9 10h6v4H9z" /></svg>
          PAUSE / STOP
        </button>
        <button id="btn-reset-laps" class="btn btn-secondary" style="font-size: 0.95rem;" disabled>Reset Lap Counter</button>
      </div>
    </section>

    <!-- Manual Jog Controls -->
    <section class="glass-card operations-card">
      <h2>
        <svg class="card-icon" xmlns="http://www.w3.org/2000/svg" fill="none" viewBox="0 0 24 24" stroke="currentColor" stroke-width="2">
          <path stroke-linecap="round" stroke-linejoin="round" d="M12 6V4m0 2a2 2 0 100 4m0-4a2 2 0 110 4m-6 8a2 2 0 100-4m0 4a2 2 0 110-4m0 4v2m0-6V4m6 6v10m6-2a2 2 0 100-4m0 4a2 2 0 110-4m0 4v2m0-6V4" />
        </svg>
        Manual Jog Controller
      </h2>
      <div style="display: flex; flex-direction: column; gap: 12px; padding: 0.5rem 0;">
        <!-- Step Size Selector -->
        <!-- Distance Travelled -->
        <div style="text-align: center; margin-bottom: 8px;">
          <label style="display: block; font-size: 0.75rem; font-weight: 600; color: var(--text-secondary); margin-bottom: 4px; text-transform: uppercase;">Distance Travelled</label>
          <div id="distance-travelled" style="font-family: var(--font-mono); color: var(--accent-emerald); font-size: 1.2rem; font-weight: bold;">0.00 cm</div>
        </div>

        <!-- Rover Movement & Steering (D-Pad) -->
        <div style="border-top: 1px solid rgba(255,255,255,0.06); padding-top: 8px;">
          <span class="info-label" style="font-size: 0.75rem; display: block; margin-bottom: 8px; text-align: center;">Rover Movement & Steering</span>
          <div class="dpad-container">
            <div class="dpad">
              <!-- Row 1 -->
              <div></div>
              <button id="btn-jog-forward" class="dpad-btn dpad-up" title="Move Forward" disabled>
                <svg xmlns="http://www.w3.org/2000/svg" fill="none" viewBox="0 0 24 24" stroke="currentColor">
                  <path stroke-linecap="round" stroke-linejoin="round" stroke-width="2.5" d="M5 10l7-7 7 7M12 3v18" />
                </svg>
              </button>
              <div></div>

              <!-- Row 2 -->
              <button id="btn-jog-turn-left" class="dpad-btn dpad-left" title="Turn Left (Spin Left)" disabled>
                <svg xmlns="http://www.w3.org/2000/svg" fill="none" viewBox="0 0 24 24" stroke="currentColor">
                  <path stroke-linecap="round" stroke-linejoin="round" stroke-width="2.2" d="M3 10h10a8 8 0 018 8v2M3 10l6 6m-6-6l6-6" />
                </svg>
              </button>
              <button id="btn-jog-turn-around" class="dpad-btn dpad-center" title="Turn Around (180° Spin)" disabled>
                <svg xmlns="http://www.w3.org/2000/svg" fill="none" viewBox="0 0 24 24" stroke="currentColor">
                  <path stroke-linecap="round" stroke-linejoin="round" stroke-width="2.2" d="M4 4v5h.582m15.356 2A8.001 8.001 0 1121.21 7.89M9 11l3-3m-3 3l3 3" />
                </svg>
              </button>
              <button id="btn-jog-turn-right" class="dpad-btn dpad-right" title="Turn Right (Spin Right)" disabled>
                <svg xmlns="http://www.w3.org/2000/svg" fill="none" viewBox="0 0 24 24" stroke="currentColor">
                  <path stroke-linecap="round" stroke-linejoin="round" stroke-width="2.2" d="M21 10H11a8 8 0 00-8 8v2M21 10l-6 6m6-6l-6-6" />
                </svg>
              </button>

              <!-- Row 3 -->
              <div></div>
              <button id="btn-jog-backward" class="dpad-btn dpad-down" title="Move Backward" disabled>
                <svg xmlns="http://www.w3.org/2000/svg" fill="none" viewBox="0 0 24 24" stroke="currentColor">
                  <path stroke-linecap="round" stroke-linejoin="round" stroke-width="2.5" d="M19 14l-7 7-7-7M12 21V3" />
                </svg>
              </button>
              <div></div>
            </div>
          </div>
        </div>

      </div>
    </section>

    <!-- Configuration Settings -->
    <section class="glass-card config-card">
      <h2>
        <svg class="card-icon" xmlns="http://www.w3.org/2000/svg" fill="none" viewBox="0 0 24 24" stroke="currentColor" stroke-width="2">
          <path stroke-linecap="round" stroke-linejoin="round" d="M10.325 4.317c.426-1.756 2.924-1.756 3.35 0a1.724 1.724 0 002.573 1.066c1.543-.94 3.31.826 2.37 2.37a1.724 1.724 0 001.065 2.572c1.756.426 1.756 2.924 0 3.35a1.724 1.724 0 00-1.066 2.573c.94 1.543-.826 3.31-2.37 2.37a1.724 1.724 0 00-2.572 1.065c-.426 1.756-2.924 1.756-3.35 0a1.724 1.724 0 00-2.573-1.066c-1.543.94-3.31-.826-2.37-2.37a1.724 1.724 0 00-1.065-2.572c-1.756-.426-1.756-2.924 0-3.35a1.724 1.724 0 001.066-2.573c-.94-1.543.826-3.31 2.37-2.37.996.608 2.296.07 2.572-1.065z" />
        </svg>
        Robot Parameter Settings
      </h2>
      <div style="display: grid; grid-template-columns: 1fr 1fr; gap: 12px; margin-bottom: 1rem;">
        <div class="form-group" style="margin-bottom: 0;">
          <label for="cfg-area-length">Area Length (cm)</label>
          <input type="text" id="cfg-area-length" style="padding-left:14px;" value="100.0">
        </div>
        <div class="form-group" style="margin-bottom: 0;">
          <label for="cfg-area-width">Area Width (cm)</label>
          <input type="text" id="cfg-area-width" style="padding-left:14px;" value="100.0">
        </div>

        <div class="form-group" style="margin-bottom: 0;">
          <label for="cfg-stroke-size">Stroke Size (cm)</label>
          <input type="text" id="cfg-stroke-size" style="padding-left:14px;" value="10.0">
        </div>
        <div class="form-group" style="margin-bottom: 0;">
          <label for="cfg-turn-steps">90-Degree Turn Steps</label>
          <input type="text" id="cfg-turn-steps" style="padding-left:14px;" value="800">
        </div>
        <div class="form-group" style="margin-bottom: 0;">
          <label for="e-steps-input">E-Steps (Steps/cm)</label>
          <input type="number" id="e-steps-input" style="padding-left:14px;" value="100.0">
        </div>
        <div class="form-group" style="margin-bottom: 0;">
          <label for="cfg-speed">Drive Speed (steps/s)</label>
          <input type="text" id="cfg-speed" style="padding-left:14px;" value="4000">
        </div>

        <div class="form-group" style="grid-column: span 2; margin-bottom: 0; display: flex; align-items: center; gap: 8px;">
          <input type="checkbox" id="cfg-force-ap" style="width: auto; height: 16px; margin: 0; cursor: pointer;">
          <label for="cfg-force-ap" style="margin-bottom: 0; cursor: pointer; text-transform: uppercase; font-size: 0.85rem; font-weight: 600; color: var(--text-secondary);">Force Access Point Mode</label>
        </div>
      </div>
      <button id="btn-save-config" class="btn btn-primary" disabled>Apply & Save Parameters</button>
    </section>

    <!-- USB/WiFi Connection Panel -->
    <section class="glass-card wifi-card" id="card-serial-config">
      <h2>
        <svg class="card-icon" xmlns="http://www.w3.org/2000/svg" fill="none" viewBox="0 0 24 24" stroke="currentColor" stroke-width="2">
          <path stroke-linecap="round" stroke-linejoin="round" d="M13 10V3L4 14h7v7l9-11h-7z" />
        </svg>
        USB Serial Connection Settings
      </h2>
      <div style="display: grid; grid-template-columns: 1fr 1fr; gap: 12px;">
        <div class="form-group">
          <label for="port-select">Select Serial COM Port</label>
          <select id="port-select">
            <option value="">Scanning for ports...</option>
          </select>
        </div>
        <div style="display: flex; gap: 8px; align-items: flex-end; padding-bottom: 1.25rem;">
          <button id="btn-connect" class="btn btn-primary" style="flex: 1;" disabled>Connect</button>
          <button id="btn-scan" class="btn btn-secondary" style="flex: 1;">Scan</button>
        </div>
      </div>
      <div class="info-grid">
        <div class="info-item">
          <div class="info-label">Active Connection Port</div>
          <div id="info-active-port" class="info-value">None</div>
        </div>
        <div class="info-item">
          <div class="info-label">USB Telemetry</div>
          <div id="info-usb-connected" class="info-value">Disconnected</div>
        </div>
      </div>
    </section>

    <!-- Wi-Fi Direct Connection Config -->
    <section class="glass-card wifi-card" id="card-wifi-config" style="display: none;">
      <h2>
        <svg class="card-icon" xmlns="http://www.w3.org/2000/svg" fill="none" viewBox="0 0 24 24" stroke="currentColor" stroke-width="2">
          <path stroke-linecap="round" stroke-linejoin="round" d="M21 12a9 9 0 01-9 9m9-9a9 9 0 00-9-9m9 9H3m9 9a9 9 0 01-9-9m9 9c1.657 0 3-4.03 3-9s-1.343-9-3-9m0 18c-1.657 0-3-4.03-3-9s1.343-9 3-9m-9 9a9 9 0 019-9" />
        </svg>
        Wi-Fi Direct Connection Settings
      </h2>
      <div style="display: grid; grid-template-columns: 1fr 1fr; gap: 12px;">
        <div class="form-group">
          <label for="wifi-ip-input">Arduino IP Address</label>
          <input type="text" id="wifi-ip-input" style="padding-left: 14px;" placeholder="e.g. 192.168.1.15">
        </div>
        <div style="display: flex; align-items: flex-end; padding-bottom: 1.25rem;">
          <button id="btn-wifi-connect" class="btn btn-primary" style="width: 100%;">Connect IP</button>
        </div>
      </div>
      <div class="info-grid">
        <div class="info-item">
          <div class="info-label">Wi-Fi Direct Connection</div>
          <div id="info-wifi-direct-connected" class="info-value">Disconnected</div>
        </div>
        <div class="info-item">
          <div class="info-label">Last Successful Poll</div>
          <div id="info-wifi-direct-time" class="info-value">Never</div>
        </div>
      </div>
    </section>

    <!-- Wi-Fi Settings Panel -->
    <section class="glass-card wifi-card">
      <h2>
        <svg class="card-icon" xmlns="http://www.w3.org/2000/svg" fill="none" viewBox="0 0 24 24" stroke="currentColor" stroke-width="2">
          <path stroke-linecap="round" stroke-linejoin="round" d="M8.111 16.404a5.5 5.5 0 017.778 0M12 20h.01m-7.08-7.071a10.5 10.5 0 0114.14 0M1.398 6.586a17.5 17.5 0 0121.2 0" />
        </svg>
        Arduino Wi-Fi Settings & Status
      </h2>
      <div style="display: grid; grid-template-columns: 1fr 1fr; gap: 12px; margin-bottom: 1rem;">
        <div class="form-group" style="margin-bottom:0;">
          <label for="wifi-ssid">Network SSID</label>
          <input type="text" id="wifi-ssid" style="padding-left: 14px;" placeholder="SSID">
        </div>
        <div class="form-group" style="margin-bottom:0;">
          <label for="wifi-pass">Password</label>
          <input type="password" id="wifi-pass" style="padding-left: 14px;" placeholder="Password">
        </div>
      </div>
      <button id="btn-save-wifi" class="btn btn-primary" style="margin-bottom: 1.25rem;" disabled>Save & Apply Wi-Fi settings</button>
      
      <div class="info-grid">
        <div class="info-item">
          <div class="info-label">Active SSID</div>
          <div id="info-wifi-ssid" class="info-value">None</div>
        </div>
        <div class="info-item">
          <div class="info-label">IP Address</div>
          <div id="info-wifi-ip" class="info-value">0.0.0.0</div>
        </div>
        <div class="info-item">
          <div class="info-label">Signal (RSSI)</div>
          <div id="info-wifi-rssi" class="info-value">N/A</div>
        </div>
        <div class="info-item">
          <div class="info-label">Status</div>
          <div id="info-wifi-status" class="info-value">Disconnected</div>
        </div>
      </div>
    </section>

    <!-- System Actions / Reboot & Flash -->
    <section class="glass-card maintenance-card">
      <h2>
        <svg class="card-icon" xmlns="http://www.w3.org/2000/svg" fill="none" viewBox="0 0 24 24" stroke="currentColor" stroke-width="2">
          <path stroke-linecap="round" stroke-linejoin="round" d="M12 6V4m0 2a2 2 0 100 4m0-4a2 2 0 110 4m-6 8a2 2 0 100-4m0 4a2 2 0 110-4m0 4v2m0-6V4m6 6v10m6-2a2 2 0 100-4m0 4a2 2 0 110-4m0 4v2m0-6V4" />
        </svg>
        System Maintenance
      </h2>
      <div style="display: flex; gap: 8px; margin-bottom: 12px;">
        <button id="btn-reboot" class="btn btn-danger" style="flex: 1; padding: 8px 12px; font-size: 0.8rem;" disabled>Reboot MCU</button>
        <button id="btn-clear-eeprom" class="btn btn-secondary" style="flex: 1; padding: 8px 12px; font-size: 0.8rem; border-color: rgba(239, 68, 68, 0.2); color: #fca5a5;" disabled>Clear Config</button>
      </div>
      
      <div style="border-top: 1px solid rgba(255,255,255,0.06); padding-top: 10px;">
        <label style="display: block; font-size: 0.75rem; font-weight: 600; color: var(--text-secondary); margin-bottom: 6px; text-transform: uppercase;">OTA Firmware Update</label>
        <input type="file" id="ota-file" accept=".bin" style="display: none;">
        <button id="btn-select-ota" class="btn btn-secondary" style="padding: 8px 12px; font-size: 0.8rem;" disabled>Select Firmware (.bin)</button>
        <button id="btn-upload-ota" class="btn btn-primary" style="display: none; margin-top: 8px; padding: 8px 12px; font-size: 0.8rem; background: var(--accent-emerald);">Upload & Flash</button>
        
        <div id="ota-progress-container" style="display: none; margin-top: 8px;">
          <div style="display: flex; justify-content: space-between; font-size: 0.7rem; color: var(--text-secondary); margin-bottom: 2px;">
            <span id="ota-status-text">Uploading...</span>
            <span id="ota-percent">0%</span>
          </div>
          <div style="width: 100%; height: 5px; background: rgba(255,255,255,0.1); border-radius: 3px; overflow: hidden;">
            <div id="ota-progress-bar" style="width: 0%; height: 100%; background: var(--accent-cyan); transition: width 0.1s ease;"></div>
          </div>
        </div>
      </div>
    </section>

    <!-- Console Log -->
    <section class="glass-card console-card">
      <div class="console-header">
        <h2>
          <svg class="card-icon" xmlns="http://www.w3.org/2000/svg" fill="none" viewBox="0 0 24 24" stroke="currentColor" stroke-width="2">
            <path stroke-linecap="round" stroke-linejoin="round" d="M8 9l3 3-3 3m5 0h3M5 20h14a2 2 0 002-2V6a2 2 0 00-2-2H5a2 2 0 00-2 2v12a2 2 0 002 2z" />
          </svg>
          Device Controller Outputs (Serial / API Logs)
        </h2>
        <button id="btn-clear-console" class="console-btn">Clear Logs</button>
      </div>
      <div class="console-wrapper" style="height: 180px;">
        <div id="console-output" class="console-body">
          <div class="console-line system">[Dashboard] Initialized. Select connection mode.</div>
        </div>
      </div>
    </section>
  </main>
`;

// Variables for DOM elements
const elModeSerial = document.querySelector('#btn-mode-serial');
const elModeWifi = document.querySelector('#btn-mode-wifi');
const elServerStatusDot = document.querySelector('#server-status-dot');
const elServerStatusText = document.querySelector('#server-status-text');

const elRobotStateBadge = document.querySelector('#robot-state-badge');
const elLapsCounterText = document.querySelector('#laps-counter-text');
const elLapsProgressBar = document.querySelector('#laps-progress-bar');
const elCoordX = document.querySelector('#coord-x');
const elCoordY = document.querySelector('#coord-y');

const elCardSerialConfig = document.querySelector('#card-serial-config');
const elCardWifiConfig = document.querySelector('#card-wifi-config');

const elPortSelect = document.querySelector('#port-select');
const elBtnConnect = document.querySelector('#btn-connect');
const elBtnScan = document.querySelector('#btn-scan');
const elInfoUsbConnected = document.querySelector('#info-usb-connected');
const elInfoActivePort = document.querySelector('#info-active-port');

const elWifiIpInput = document.querySelector('#wifi-ip-input');
const elBtnWifiConnect = document.querySelector('#btn-wifi-connect');
const elInfoWifiDirectConnected = document.querySelector('#info-wifi-direct-connected');
const elInfoWifiDirectTime = document.querySelector('#info-wifi-direct-time');

const elWifiSsidInput = document.querySelector('#wifi-ssid');
const elWifiPassInput = document.querySelector('#wifi-pass');
const elBtnSaveWifi = document.querySelector('#btn-save-wifi');

const elInfoWifiSsid = document.querySelector('#info-wifi-ssid');
const elInfoWifiIp = document.querySelector('#info-wifi-ip');
const elInfoWifiRssi = document.querySelector('#info-wifi-rssi');
const elInfoWifiStatus = document.querySelector('#info-wifi-status');

const elBtnStart = document.querySelector('#btn-start');
const elBtnStop = document.querySelector('#btn-stop');
const elBtnResetLaps = document.querySelector('#btn-reset-laps');

const elBtnReboot = document.querySelector('#btn-reboot');
const elBtnClearEeprom = document.querySelector('#btn-clear-eeprom');
const elConsoleOutput = document.querySelector('#console-output');
const elBtnClearConsole = document.querySelector('#btn-clear-console');

// Configuration fields
const elCfgAreaLength = document.querySelector('#cfg-area-length');
const elCfgAreaWidth = document.querySelector('#cfg-area-width');
const elCfgStrokeSize = document.querySelector('#cfg-stroke-size');
const elCfgTurnSteps = document.querySelector('#cfg-turn-steps');
const elCfgSpeed = document.querySelector('#cfg-speed');
const elCfgForceAP = document.querySelector('#cfg-force-ap');
const elBtnSaveConfig = document.querySelector('#btn-save-config');

// Jog buttons
const elBtnJogForward = document.querySelector('#btn-jog-forward');
const elBtnJogBackward = document.querySelector('#btn-jog-backward');
const elBtnJogTurnLeft = document.querySelector('#btn-jog-turn-left');
const elBtnJogTurnRight = document.querySelector('#btn-jog-turn-right');
const elBtnJogTurnAround = document.querySelector('#btn-jog-turn-around');

const elEStepsInput = document.querySelector('#e-steps-input');

// Load E-Steps from local storage
const savedESteps = localStorage.getItem('eSteps');
if (savedESteps && elEStepsInput) elEStepsInput.value = savedESteps;

// Save E-Steps on change
if (elEStepsInput) {
  elEStepsInput.addEventListener('input', (e) => {
    localStorage.setItem('eSteps', e.target.value);
  });
}

// OTA Elements
const elOtaFile = document.querySelector('#ota-file');
const elBtnSelectOta = document.querySelector('#btn-select-ota');
const elBtnUploadOta = document.querySelector('#btn-upload-ota');
const elOtaProgressContainer = document.querySelector('#ota-progress-container');
const elOtaStatusText = document.querySelector('#ota-status-text');
const elOtaPercent = document.querySelector('#ota-percent');
const elOtaProgressBar = document.querySelector('#ota-progress-bar');

// API URL configurations
const BACKEND_HOST = window.location.hostname || 'localhost';
const API_URL = `http://${BACKEND_HOST}:3001`;
const WS_URL = `ws://${BACKEND_HOST}:3001`;

let ws = null;

// Helper to safely parse JSON responses
async function safelyParseJson(res) {
  const contentType = res.headers.get('content-type');
  if (contentType && contentType.includes('application/json')) {
    return await res.json();
  } else {
    const text = await res.text();
    console.error('Non-JSON response received:', text);
    throw new Error('Server returned HTML/text instead of JSON. Check backend logs.');
  }
}

// Write to Console
function addLog(text, type = 'incoming') {
  const line = document.createElement('div');
  line.className = `console-line ${type}`;
  line.textContent = `[${new Date().toLocaleTimeString()}] ${text}`;
  elConsoleOutput.appendChild(line);
  elConsoleOutput.scrollTop = elConsoleOutput.scrollHeight;
}

// Mode Selection Handler
function setMode(mode) {
  state.mode = mode;
  if (mode === 'serial') {
    elModeSerial.classList.add('active');
    elModeWifi.classList.remove('active');
    elCardSerialConfig.style.display = 'block';
    elCardWifiConfig.style.display = 'none';
    addLog('[Dashboard] Switched to USB Serial Bridge Mode', 'system');
    
    if (state.wifiDirectPolling) {
      clearInterval(state.wifiDirectPolling);
      state.wifiDirectPolling = null;
    }
    
    initWebSocket();
    fetchPorts();
  } else {
    elModeSerial.classList.remove('active');
    elModeWifi.classList.add('active');
    elCardSerialConfig.style.display = 'none';
    elCardWifiConfig.style.display = 'block';
    addLog('[Dashboard] Switched to Wi-Fi Direct Mode', 'system');
    
    if (ws) {
      ws.close();
    }
    elServerStatusDot.className = 'status-dot';
    elServerStatusText.textContent = 'Server Bypassed';
    
    const savedIp = localStorage.getItem('wifi_direct_ip');
    if (savedIp) {
      elWifiIpInput.value = savedIp;
      state.wifiDirectIp = savedIp;
    }
    
    updateConnectionStatus();
  }
}

elModeSerial.addEventListener('click', () => setMode('serial'));
elModeWifi.addEventListener('click', () => setMode('wifi-direct'));

// Initialize WebSocket
function initWebSocket() {
  if (state.mode !== 'serial') return;
  if (ws && (ws.readyState === WebSocket.CONNECTING || ws.readyState === WebSocket.OPEN)) return;

  addLog('[Dashboard] Connecting to backend server...', 'system');
  ws = new WebSocket(WS_URL);

  ws.onopen = () => {
    state.serverConnected = true;
    elServerStatusDot.className = 'status-dot active';
    elServerStatusText.textContent = 'Server Online';
    addLog('[Dashboard] Connected to backend server.', 'success');
    fetchPorts();
  };

  ws.onmessage = (event) => {
    try {
      const msg = JSON.parse(event.data);
      if (msg.type === 'status') {
        updateArduinoData(msg.data);
      } else if (msg.type === 'log') {
        addLog(msg.data, 'incoming');
      }
    } catch (err) {
      console.error('Error parsing WS message:', err);
    }
  };

  ws.onclose = () => {
    state.serverConnected = false;
    state.arduinoConnected = false;
    elServerStatusDot.className = 'status-dot error';
    elServerStatusText.textContent = 'Server Offline';
    addLog('[Dashboard] Lost connection to backend server.', 'error');
    updateConnectionStatus();
    setTimeout(initWebSocket, 3000);
  };
}

// Fetch available ports
async function fetchPorts() {
  if (!state.serverConnected) return;
  try {
    const response = await fetch(`${API_URL}/api/ports`);
    const ports = await safelyParseJson(response);
    state.availablePorts = ports;
    
    elPortSelect.innerHTML = '';
    if (ports.length === 0) {
      elPortSelect.innerHTML = '<option value="">No serial ports found</option>';
      elBtnConnect.disabled = true;
      return;
    }

    ports.forEach(port => {
      const friendlyName = port.friendlyName || port.path;
      const opt = document.createElement('option');
      opt.value = port.path;
      opt.textContent = friendlyName;
      if (port.vendorId === '2341' || (port.manufacturer && port.manufacturer.toLowerCase().includes('arduino'))) {
        opt.selected = true;
      }
      elPortSelect.appendChild(opt);
    });

    elBtnConnect.disabled = false;
  } catch (err) {
    addLog(`[Dashboard] Failed to fetch ports: ${err.message}`, 'error');
  }
}

// Connect/Disconnect USB Port
async function connectPort() {
  const path = elPortSelect.value;
  if (!path) return;
  try {
    addLog(`[Dashboard] Connecting to port ${path}...`, 'system');
    const res = await fetch(`${API_URL}/api/connect`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ path })
    });
    const data = await safelyParseJson(res);
    addLog(`[Dashboard] Port connect request: ${data.message}`, 'system');
  } catch (err) {
    addLog(`[Dashboard] Failed to send connect request: ${err.message}`, 'error');
  }
}

async function disconnectPort() {
  try {
    addLog('[Dashboard] Disconnecting serial port...', 'system');
    const res = await fetch(`${API_URL}/api/disconnect`, { method: 'POST' });
    const data = await safelyParseJson(res);
    addLog(`[Dashboard] Port disconnect request: ${data.message}`, 'system');
  } catch (err) {
    addLog(`[Dashboard] Failed to send disconnect request: ${err.message}`, 'error');
  }
}

// Start / Stop / Reset Laps
async function sendCommand(endpoint) {
  if (state.mode === 'serial') {
    try {
      addLog(`[Dashboard] Sending command to ${endpoint}...`, 'system');
      const res = await fetch(`${API_URL}${endpoint}`, { method: 'POST' });
      const data = await safelyParseJson(res);
      addLog(`[Dashboard] Server response: ${data.message || data.error}`, res.ok ? 'success' : 'error');
    } catch (err) {
      addLog(`[Dashboard] Command failed: ${err.message}`, 'error');
    }
  } else {
    // Wi-Fi Direct Mode
    try {
      addLog(`[Dashboard] Direct POST command to http://${state.wifiDirectIp}${endpoint}...`, 'system');
      const res = await fetch(`http://${state.wifiDirectIp}${endpoint}`, { method: 'POST', mode: 'cors' });
      const data = await safelyParseJson(res);
      addLog(`[Dashboard] Direct Wifi Response: ${data.message}`, 'success');
    } catch (err) {
      addLog(`[Dashboard] Direct Wifi Command failed: ${err.message}`, 'error');
    }
  }
}

elBtnStart.addEventListener('click', () => sendCommand('/api/start'));
elBtnStop.addEventListener('click', () => sendCommand('/api/stop'));
elBtnResetLaps.addEventListener('click', () => sendCommand('/api/reset_laps'));

// Save robot parameter configurations
async function saveConfig() {
  const areaLength = parseFloat(elCfgAreaLength.value);
  const areaWidth = parseFloat(elCfgAreaWidth.value);
  const strokeSize = parseFloat(elCfgStrokeSize.value);
  const eSteps = parseFloat(document.querySelector('#e-steps-input').value) || 100.0;
  const turnSteps90 = parseInt(elCfgTurnSteps.value);
  const maxSpeed = parseFloat(elCfgSpeed.value);
  const forceAP = elCfgForceAP.checked ? 1 : 0;

  if (isNaN(areaLength) || isNaN(areaWidth) || isNaN(strokeSize) || isNaN(turnSteps90) || isNaN(maxSpeed)) {
    alert('Please enter valid numeric parameters.');
    return;
  }

  const configData = { areaLength, areaWidth, strokeSize, eSteps, turnSteps90, maxSpeed, forceAP };

  if (state.mode === 'serial') {
    try {
      addLog('[Dashboard] Sending motor configuration to Arduino...', 'system');
      const res = await fetch(`${API_URL}/api/config`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(configData)
      });
      const data = await safelyParseJson(res);
      addLog(`[Dashboard] Configuration: ${data.message || data.error}`, res.ok ? 'success' : 'error');
    } catch (err) {
      addLog(`[Dashboard] Config upload failed: ${err.message}`, 'error');
    }
  } else {
    // Wi-Fi Direct (Serial format parsed inside Arduino)
    try {
      addLog(`[Dashboard] Direct POST config parameters to http://${state.wifiDirectIp}/api/config...`, 'system');
      const res = await fetch(`http://${state.wifiDirectIp}/api/config`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(configData),
        mode: 'cors'
      });
      addLog(`[Dashboard] Direct config applied.`, 'success');
    } catch (err) {
      addLog(`[Dashboard] Direct config upload failed: ${err.message}`, 'error');
    }
  }
  state.lastSaveTime = Date.now();
  state.hasUnsavedChanges = false;
}
elBtnSaveConfig.addEventListener('click', saveConfig);

// Jog Motors Handling
async function sendJog(motor, steps) {
  addLog(`[Dashboard] Jogging motor ${motor} by ${steps} steps...`, 'system');
  if (state.mode === 'serial') {
    try {
      const res = await fetch(`${API_URL}/api/jog`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ motor, steps })
      });
      const data = await safelyParseJson(res);
      if (!res.ok) addLog(`[Dashboard] Error: ${data.error}`, 'error');
    } catch (err) {
      addLog(`[Dashboard] Jog command failed: ${err.message}`, 'error');
    }
  } else {
    // Wi-Fi Direct Mode
    try {
      addLog(`[Dashboard] Direct POST jog to http://${state.wifiDirectIp}/api/jog/${motor}/${steps}...`, 'system');
      const res = await fetch(`http://${state.wifiDirectIp}/api/jog/${motor}/${steps}`, {
        method: 'POST',
        mode: 'cors'
      });
      const data = await safelyParseJson(res);
      if (!res.ok) addLog(`[Dashboard] Error: ${data.error || 'Direct jog failed'}`, 'error');
    } catch (err) {
      addLog(`[Dashboard] Direct Wifi Jog failed: ${err.message}`, 'error');
    }
  }
}

async function sendSteer(direction, active) {
  if (state.mode === 'serial') {
    try {
      await fetch(`${API_URL}/api/steer`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ direction, state: active })
      });
    } catch (err) {
      console.error('Steer failed:', err);
    }
  } else {
    // Wi-Fi Direct
    try {
      await fetch(`http://${state.wifiDirectIp}/api/steer/${direction}/${active}`, {
        method: 'POST',
        mode: 'cors'
      });
    } catch (err) {
      console.error('Direct steer failed:', err);
    }
  }
}

// Forward (Up) - clickable switch (toggle)
elBtnJogForward.addEventListener('click', () => {
  if (state.isMovingForward) {
    sendCommand('/api/stop');
    state.isMovingForward = false;
  } else {
    sendJog('F', 1000000);
    state.isMovingForward = true;
    state.isMovingBackward = false;
    state.startPos = state.robotY;
  }
});

// Backward (Down) - clickable switch (toggle)
elBtnJogBackward.addEventListener('click', () => {
  if (state.isMovingBackward) {
    sendCommand('/api/stop');
    state.isMovingBackward = false;
  } else {
    sendJog('B', 1000000);
    state.isMovingBackward = true;
    state.isMovingForward = false;
    state.startPos = state.robotY;
  }
});

// Left steering nudge (holds to stop inside motor)
elBtnJogTurnLeft.addEventListener('mousedown', () => sendSteer('L', 1));
elBtnJogTurnLeft.addEventListener('touchstart', (e) => { e.preventDefault(); sendSteer('L', 1); }, { passive: false });
elBtnJogTurnLeft.addEventListener('mouseup', () => sendSteer('L', 0));
elBtnJogTurnLeft.addEventListener('touchend', () => sendSteer('L', 0));
elBtnJogTurnLeft.addEventListener('mouseleave', () => sendSteer('L', 0));

// Right steering nudge (holds to stop inside motor)
elBtnJogTurnRight.addEventListener('mousedown', () => sendSteer('R', 1));
elBtnJogTurnRight.addEventListener('touchstart', (e) => { e.preventDefault(); sendSteer('R', 1); }, { passive: false });
elBtnJogTurnRight.addEventListener('mouseup', () => sendSteer('R', 0));
elBtnJogTurnRight.addEventListener('touchend', () => sendSteer('R', 0));
elBtnJogTurnRight.addEventListener('mouseleave', () => sendSteer('R', 0));

elBtnJogTurnAround.addEventListener('click', () => sendJog('A', state.jogStepSize));


// Step size selection buttons
document.querySelectorAll('.jog-step-btn').forEach(btn => {
  btn.addEventListener('click', (e) => {
    document.querySelectorAll('.jog-step-btn').forEach(b => {
      b.classList.remove('active');
      b.style.borderColor = 'var(--card-border)';
      b.style.color = 'var(--text-secondary)';
    });
    btn.classList.add('active');
    btn.style.borderColor = 'var(--accent-cyan)';
    btn.style.color = 'var(--accent-cyan)';
    state.jogStepSize = parseInt(btn.getAttribute('data-step'));
    addLog(`[Dashboard] Jog step size set to ${state.jogStepSize} steps.`, 'system');
  });
});

// Wi-Fi credentials save
async function applyWifi() {
  const ssid = elWifiSsidInput.value.trim();
  const password = elWifiPassInput.value;
  if (!ssid) {
    alert('Please enter a SSID');
    return;
  }

  if (state.mode === 'serial') {
    try {
      addLog(`[Dashboard] Sending Wi-Fi credentials to Arduino (SSID: ${ssid})...`, 'system');
      const res = await fetch(`${API_URL}/api/wifi`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ ssid, password })
      });
      const data = await safelyParseJson(res);
      addLog(`[Dashboard] ${data.message || data.error}`, res.ok ? 'success' : 'error');
    } catch (err) {
      addLog(`[Dashboard] Failed to send Wi-Fi settings: ${err.message}`, 'error');
    }
  }
}
elBtnSaveWifi.addEventListener('click', applyWifi);

// MCU Actions
elBtnReboot.addEventListener('click', () => resetDevice());
elBtnClearEeprom.addEventListener('click', () => clearEEPROM());

async function resetDevice() {
  if (confirm('Reboot Arduino microcontroller?')) {
    sendCommand('/api/reset');
  }
}

async function clearEEPROM() {
  if (confirm('Erase Wi-Fi settings and restore robot defaults?')) {
    sendCommand('/api/clear');
    state.lastSaveTime = Date.now();
    state.hasUnsavedChanges = false;
  }
}

// Wi-Fi Direct connection handling
function startWifiDirectPolling() {
  const ip = elWifiIpInput.value.trim();
  if (!ip) {
    alert('Please enter a valid IP address.');
    return;
  }
  const ipPattern = /^(25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)\.(25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)\.(25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)\.(25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)$/;
  if (!ipPattern.test(ip)) {
    alert('Invalid IP format.');
    return;
  }

  state.wifiDirectIp = ip;
  localStorage.setItem('wifi_direct_ip', ip);
  
  if (state.wifiDirectPolling) {
    clearInterval(state.wifiDirectPolling);
  }

  addLog(`[Dashboard] Starting Wi-Fi polling direct to ${ip}...`, 'system');
  pollWifiDirectDevice();
  state.wifiDirectPolling = setInterval(pollWifiDirectDevice, 2000);
}

async function pollWifiDirectDevice() {
  try {
    const response = await fetch(`http://${state.wifiDirectIp}/api/status`, {
      method: 'GET',
      mode: 'cors',
      headers: { 'Accept': 'application/json' }
    });
    if (response.ok) {
      const data = await safelyParseJson(response);
      state.arduinoConnected = true;
      elInfoWifiDirectTime.textContent = new Date().toLocaleTimeString();
      updateArduinoData({
        ...data,
        connected: true,
        portName: `Wi-Fi (${state.wifiDirectIp})`
      });
    } else {
      throw new Error(`HTTP ${response.status}`);
    }
  } catch (err) {
    state.arduinoConnected = false;
    addLog(`[Dashboard] Wi-Fi Direct connection error: ${err.message}. Check router, AP isolation, or IP address.`, 'error');
    updateArduinoData({
      connected: false,
      state: 'IDLE',
      headLaps: 0,
      targetLaps: 206,
      nozzlePos: 0,
      robotX: 0,
      robotY: 0,
      wifi_status: 6,
      ip_address: '0.0.0.0',
      ssid: '',
      rssi: 0
    });
  }
}

// OTA Update code
elBtnSelectOta.addEventListener('click', () => elOtaFile.click());
elOtaFile.addEventListener('change', () => {
  if (elOtaFile.files.length > 0) {
    elBtnSelectOta.textContent = `${elOtaFile.files[0].name.substring(0, 15)}...`;
    elBtnUploadOta.style.display = 'block';
  } else {
    elBtnSelectOta.textContent = 'Select Firmware (.bin)';
    elBtnUploadOta.style.display = 'none';
  }
});

elBtnUploadOta.addEventListener('click', () => {
  const file = elOtaFile.files[0];
  if (!file) return;

  let targetIp = (state.mode === 'serial') ? state.ip_address : state.wifiDirectIp;
  if (!targetIp || targetIp === '0.0.0.0') {
    alert('Arduino must be connected to Wi-Fi with a valid IP address to receive OTA files.');
    return;
  }

  if (!confirm(`Upload and flash firmware "${file.name}" to Arduino at ${targetIp}?`)) return;

  const xhr = new XMLHttpRequest();
  elOtaProgressContainer.style.display = 'block';
  elBtnSelectOta.disabled = true;
  elBtnUploadOta.disabled = true;
  elOtaStatusText.textContent = 'Uploading...';
  elOtaPercent.textContent = '0%';
  elOtaProgressBar.style.width = '0%';
  
  addLog(`[Dashboard] Starting OTA wireless upload of ${file.name} to ${targetIp}...`, 'system');

  xhr.upload.onprogress = (e) => {
    if (e.lengthComputable) {
      const pct = Math.round((e.loaded / e.total) * 100);
      elOtaPercent.textContent = `${pct}%`;
      elOtaProgressBar.style.width = `${pct}%`;
    }
  };

  xhr.onload = () => {
    elBtnSelectOta.disabled = false;
    elBtnUploadOta.disabled = false;
    if (xhr.status === 200) {
      elOtaStatusText.textContent = 'Success! Rebooting...';
      addLog('[Dashboard] OTA Flashing successful! Device is rebooting.', 'success');
      setTimeout(() => {
        elOtaProgressContainer.style.display = 'none';
        elBtnSelectOta.textContent = 'Select Firmware (.bin)';
        elBtnUploadOta.style.display = 'none';
        elOtaFile.value = '';
      }, 4000);
    } else {
      elOtaStatusText.textContent = 'Upload Failed';
      addLog(`[Dashboard] OTA failed (HTTP ${xhr.status}): ${xhr.responseText}`, 'error');
    }
  };

  xhr.onerror = () => {
    elBtnSelectOta.disabled = false;
    elBtnUploadOta.disabled = false;
    elOtaStatusText.textContent = 'Upload Failed';
    addLog('[Dashboard] OTA connection error.', 'error');
  };

  xhr.open('POST', `http://${targetIp}/api/update`, true);
  xhr.send(file);
});

// Update State & UI
function updateArduinoData(data) {
  state.arduinoConnected = data.connected;
  state.robotState = data.state || 'IDLE';
  
  if (state.robotState === 'IDLE' || state.robotState === 'COMPLETED') {
    state.isMovingForward = false;
    state.isMovingBackward = false;
  }
  state.accumulatedWidth = data.accumulatedWidth || 0;
  state.areaWidth = data.areaWidth || 100.0;
  state.areaLength = data.areaLength || 100.0;
  state.strokeSize = data.strokeSize || 10.0;
  state.eSteps = data.eSteps || 100.0;
  state.turnSteps90 = data.turnSteps90 || 800;
  state.nozzlePos = data.nozzlePos || 0;
  state.robotX = data.robotX || 0;
  state.robotY = data.robotY || 0;
  state.stepsToMoveHead = data.stepsToMoveHead || 19000;
  
  state.maxSpeed = data.maxSpeed || 4000.0;
  state.maxSpeedHead = data.maxSpeedHead || 5000.0;
  state.forceAP = data.forceAP !== undefined ? (data.forceAP === 1) : false;
  
  if (state.arduinoConnected && !state.hasUnsavedChanges && (Date.now() - state.lastSaveTime > 2000)) {
    if (document.activeElement !== elCfgAreaLength) elCfgAreaLength.value = state.areaLength;
    if (document.activeElement !== elCfgAreaWidth) elCfgAreaWidth.value = state.areaWidth;
    if (document.activeElement !== elCfgStrokeSize) elCfgStrokeSize.value = state.strokeSize;
    if (document.activeElement !== elCfgTurnSteps) elCfgTurnSteps.value = state.turnSteps90;
    if (document.activeElement !== document.querySelector('#e-steps-input')) document.querySelector('#e-steps-input').value = state.eSteps;
    if (document.activeElement !== elCfgSpeed) elCfgSpeed.value = state.maxSpeed;
    if (elCfgForceAP && document.activeElement !== elCfgForceAP) elCfgForceAP.checked = state.forceAP;
  }

  if (!state.arduinoConnected) {
    state.lastSaveTime = 0;
    state.hasUnsavedChanges = false;
  }

  state.wifi_status = data.wifi_status !== undefined ? data.wifi_status : 6;
  state.ip_address = data.ip_address || '0.0.0.0';
  state.ssid = data.ssid || '';
  state.rssi = data.rssi || 0;
  state.portName = data.portName || null;

  updateUI();
}

function updateConnectionStatus() {
  const isWifiConnected = ((state.wifi_status === 3 || state.wifi_status === 7 || state.wifi_status === 8) && state.ip_address && state.ip_address !== '0.0.0.0');
  
  if (state.mode === 'serial') {
    if (state.arduinoConnected) {
      elInfoUsbConnected.textContent = 'Connected';
      elInfoUsbConnected.style.color = 'var(--accent-emerald)';
      elInfoActivePort.textContent = state.portName || 'Unknown';
      elBtnConnect.textContent = 'Disconnect Port';
      elBtnConnect.className = 'btn btn-secondary';
      elBtnConnect.disabled = false;
      
      setControlButtonsDisabled(false);
      elBtnSelectOta.disabled = !isWifiConnected;
    } else {
      elInfoUsbConnected.textContent = 'Disconnected';
      elInfoUsbConnected.style.color = 'var(--text-muted)';
      elInfoActivePort.textContent = 'None';
      elBtnConnect.textContent = 'Connect Port';
      elBtnConnect.className = 'btn btn-primary';
      
      setControlButtonsDisabled(true);
      elBtnSelectOta.disabled = true;
    }
  } else {
    if (state.arduinoConnected) {
      elInfoWifiDirectConnected.textContent = 'Connected';
      elInfoWifiDirectConnected.style.color = 'var(--accent-emerald)';
      elBtnWifiConnect.textContent = 'Disconnect IP';
      elBtnWifiConnect.className = 'btn btn-secondary';
      
      setControlButtonsDisabled(false);
      elBtnSelectOta.disabled = false;
    } else {
      elInfoWifiDirectConnected.textContent = 'Disconnected';
      elInfoWifiDirectConnected.style.color = 'var(--text-muted)';
      elBtnWifiConnect.textContent = 'Connect IP';
      elBtnWifiConnect.className = 'btn btn-primary';
      
      setControlButtonsDisabled(true);
      elBtnSelectOta.disabled = true;
    }
  }
}

function setControlButtonsDisabled(disabled) {
  elBtnStart.disabled = disabled;
  elBtnStop.disabled = disabled;
  elBtnResetLaps.disabled = disabled;
  elBtnSaveConfig.disabled = disabled;
  elBtnSaveWifi.disabled = disabled;
  elBtnReboot.disabled = disabled;
  elBtnClearEeprom.disabled = disabled;

  // Jog buttons
  elBtnJogForward.disabled = disabled;
  elBtnJogBackward.disabled = disabled;
  elBtnJogTurnLeft.disabled = disabled;
  elBtnJogTurnRight.disabled = disabled;
  elBtnJogTurnAround.disabled = disabled;

}

// Convert Wifi status code to text
function getWifiStatusText(code) {
  switch (code) {
    case 0: return 'Idle';
    case 1: return 'No SSID';
    case 2: return 'Scan Finished';
    case 3: return 'Connected';
    case 4: return 'Connect Failed';
    case 5: return 'Lost Connection';
    case 6: return 'Disconnected';
    case 7: return 'AP Mode Active';
    case 8: return 'AP Mode Active';
    default: return 'Unknown (' + code + ')';
  }
}

// Update the DOM elements with current state values
function updateUI() {
  elRobotStateBadge.textContent = state.robotState;
  if (state.robotState === 'SWEEPING') {
    elRobotStateBadge.style.color = 'var(--accent-cyan)';
  } else if (state.robotState === 'STEPPING') {
    elRobotStateBadge.style.color = 'var(--accent-emerald)';
  } else if (state.robotState === 'COMPLETED') {
    elRobotStateBadge.style.color = 'var(--accent-amber)';
  } else {
    elRobotStateBadge.style.color = 'var(--text-secondary)';
  }

  if (elCoordX) elCoordX.textContent = state.robotX;
  if (elCoordY) elCoordY.textContent = state.robotY;

  elLapsCounterText.textContent = `${state.accumulatedWidth.toFixed(1)} / ${state.areaWidth.toFixed(1)}`;
  const progressPct = state.areaWidth > 0 ? Math.min(Math.max((state.accumulatedWidth / state.areaWidth) * 100, 0), 100) : 0;
  elLapsProgressBar.style.width = `${progressPct}%`;
  
  if (state.startPos !== null && state.robotY !== undefined) {
      const eSteps = parseFloat(document.querySelector('#e-steps-input')?.value || 100);
      const distance = Math.abs(state.robotY - state.startPos) / eSteps;
      const elDistance = document.querySelector('#distance-travelled');
      if (elDistance) elDistance.textContent = distance.toFixed(2) + ' cm';
  }

  drawVisualizer();

  elInfoWifiSsid.textContent = state.ssid || 'None';
  elInfoWifiIp.textContent = state.ip_address || '0.0.0.0';
  elInfoWifiStatus.textContent = getWifiStatusText(state.wifi_status);

  if (state.wifi_status === 3 || state.wifi_status === 7 || state.wifi_status === 8) {
    elInfoWifiStatus.style.color = 'var(--accent-emerald)';
  } else if (state.wifi_status === 6) {
    elInfoWifiStatus.style.color = 'var(--text-muted)';
  } else {
    elInfoWifiStatus.style.color = 'var(--accent-amber)';
  }

  if (state.wifi_status === 3 && state.rssi !== 0) {
    elInfoWifiRssi.innerHTML = `
      <div class="wifi-strength" id="rssi-container">
        <span>${state.rssi} dBm</span>
        <div class="wifi-bars">
          <div class="wifi-bar"></div>
          <div class="wifi-bar"></div>
          <div class="wifi-bar"></div>
          <div class="wifi-bar"></div>
        </div>
      </div>
    `;
    const rssiContainer = document.querySelector('#rssi-container');
    if (state.rssi > -60) {
      rssiContainer.className = 'wifi-strength rssi-good';
    } else if (state.rssi > -80) {
      rssiContainer.className = 'wifi-strength rssi-medium';
    } else {
      rssiContainer.className = 'wifi-strength rssi-poor';
    }
  } else {
    elInfoWifiRssi.textContent = 'N/A';
  }

  updateConnectionStatus();
}

// Event Listeners for COM port connections
elBtnScan.addEventListener('click', fetchPorts);
elBtnConnect.addEventListener('click', () => {
  if (state.arduinoConnected) {
    disconnectPort();
  } else {
    connectPort();
  }
});

elBtnWifiConnect.addEventListener('click', () => {
  if (state.mode === 'wifi-direct') {
    if (state.wifiDirectPolling) {
      clearInterval(state.wifiDirectPolling);
      state.wifiDirectPolling = null;
      state.arduinoConnected = false;
      addLog('[Dashboard] Direct Wi-Fi polling stopped.', 'system');
      updateConnectionStatus();
    } else {
      startWifiDirectPolling();
    }
  }
});

elBtnClearConsole.addEventListener('click', () => {
  elConsoleOutput.innerHTML = '<div class="console-line system">[Dashboard] Console log cleared.</div>';
});

// Event listeners to track when parameters are modified by the user
const configInputs = [elCfgAreaLength, elCfgAreaWidth, elCfgStrokeSize, elCfgTurnSteps, elCfgSpeed, elCfgForceAP, document.querySelector('#e-steps-input')];
configInputs.forEach(input => {
  if (input) {
    input.addEventListener('change', () => { state.hasUnsavedChanges = true; });
    input.addEventListener('input', () => { state.hasUnsavedChanges = true; });
  }
});

// Setup default mode
setMode('serial');

function drawVisualizer() {
  const canvas = document.querySelector('#visualizer-canvas');
  if (!canvas) return;
  const ctx = canvas.getContext('2d');
  const w = canvas.width;
  const h = canvas.height;

  ctx.clearRect(0, 0, w, h);

  const pad = 12;
  const drawW = w - pad * 2;
  const drawH = h - pad * 2;

  const areaW = Math.max(state.areaWidth || 100, 1);
  const areaL = Math.max(state.areaLength || 100, 1);
  const strokeS = Math.max(state.strokeSize || 10, 1);

  // Background bounding rectangle
  ctx.strokeStyle = 'rgba(255, 255, 255, 0.25)';
  ctx.lineWidth = 1.5;
  ctx.strokeRect(pad, pad, drawW, drawH);

  // Calculate strokes grid
  const totalStrokes = Math.max(Math.ceil(areaW / strokeS), 1);
  const strokePxWidth = (strokeS / areaW) * drawW;
  const currentAcc = Math.min(state.accumulatedWidth || 0, areaW);
  const completedStrokes = Math.floor(currentAcc / strokeS);

  // Paint completed & active strokes
  for (let i = 0; i < totalStrokes; i++) {
    const strokeX = pad + i * strokePxWidth;
    const isDone = (i < completedStrokes);
    const isCurrent = (i === completedStrokes);

    if (isDone) {
      ctx.fillStyle = 'rgba(16, 185, 129, 0.35)'; // Emerald filled stroke
      ctx.fillRect(strokeX, pad, Math.min(strokePxWidth, pad + drawW - strokeX), drawH);
    } else if (isCurrent && state.robotState === 'SWEEPING') {
      ctx.fillStyle = 'rgba(6, 182, 212, 0.25)'; // Active stroke cyan
      ctx.fillRect(strokeX, pad, Math.min(strokePxWidth, pad + drawW - strokeX), drawH);
    }

    ctx.strokeStyle = 'rgba(255, 255, 255, 0.08)';
    ctx.lineWidth = 1;
    ctx.strokeRect(strokeX, pad, Math.min(strokePxWidth, pad + drawW - strokeX), drawH);
  }

  // Draw projected lawnmower pattern trajectory lines
  ctx.beginPath();
  ctx.strokeStyle = 'rgba(6, 182, 212, 0.35)';
  ctx.setLineDash([3, 3]);
  for (let i = 0; i < totalStrokes; i++) {
    const cx = pad + (i + 0.5) * strokePxWidth;
    if (cx > pad + drawW) break;
    if (i % 2 === 0) {
      ctx.moveTo(cx, pad);
      ctx.lineTo(cx, pad + drawH);
      if (i < totalStrokes - 1) {
        const nextCx = pad + (i + 1.5) * strokePxWidth;
        ctx.lineTo(Math.min(nextCx, pad + drawH), pad + drawH);
      }
    } else {
      ctx.moveTo(cx, pad + drawH);
      ctx.lineTo(cx, pad);
      if (i < totalStrokes - 1) {
        const nextCx = pad + (i + 1.5) * strokePxWidth;
        ctx.lineTo(Math.min(nextCx, pad + drawH), pad);
      }
    }
  }
  ctx.stroke();
  ctx.setLineDash([]);

  // Rover Live Position Marker
  const currentStrokeIndex = completedStrokes;
  const currentStrokeX = Math.min(pad + (currentStrokeIndex + 0.5) * strokePxWidth, pad + drawW);

  const eSteps = parseFloat(document.querySelector('#e-steps-input')?.value || 100);
  let curYCm = 0;
  if (state.startPos !== null && state.robotY !== undefined) {
    curYCm = Math.abs(state.robotY - state.startPos) / eSteps;
  }
  const yRatio = Math.min(Math.max(curYCm / areaL, 0), 1);
  const curYPx = (currentStrokeIndex % 2 === 0) ? (pad + yRatio * drawH) : (pad + (1 - yRatio) * drawH);

  // Pulse effect around marker if active
  ctx.fillStyle = '#06b6d4';
  ctx.shadowColor = '#06b6d4';
  ctx.shadowBlur = 10;
  ctx.beginPath();
  ctx.arc(currentStrokeX, curYPx, 6, 0, Math.PI * 2);
  ctx.fill();
  ctx.shadowBlur = 0;
}
