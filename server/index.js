const express = require('express');
const http = require('http');
const WebSocket = require('ws');
const cors = require('cors');
const { SerialPort } = require('serialport');
const { ReadlineParser } = require('@serialport/parser-readline');

const app = express();
app.use(cors());
app.use(express.json());

const server = http.createServer(app);
const wss = new WebSocket.Server({ server });

let currentPort = null;
let currentParser = null;
let lastKnownStatus = {
  connected: false,
  state: "IDLE",
  accumulatedWidth: 0.0,
  areaWidth: 100.0,
  areaLength: 100.0,
  strokeSize: 10.0,
  eSteps: 100.0,
  turnSteps90: 800,
  nozzlePos: 0,
  robotX: 0,
  robotY: 0,
  maxSpeed: 4000.0,
  wifi_status: 6,
  ip_address: "0.0.0.0",
  ssid: "",
  rssi: 0,
  portName: null
};

// WebSocket connection handling
wss.on('connection', (ws) => {
  console.log('Client connected to WebSocket');
  ws.send(JSON.stringify({ type: 'status', data: lastKnownStatus }));

  ws.on('close', () => {
    console.log('Client disconnected from WebSocket');
  });
});

// Broadcast helper
function broadcast(type, data) {
  const message = JSON.stringify({ type, data });
  wss.clients.forEach((client) => {
    if (client.readyState === WebSocket.OPEN) {
      client.send(message);
    }
  });
}

// Auto-connect to Arduino Uno R4 WiFi on startup
async function autoConnect() {
  try {
    const ports = await SerialPort.list();
    console.log('Available ports:', ports);
    
    const arduinoPort = ports.find(p => 
      p.vendorId === '2341' || 
      (p.manufacturer && p.manufacturer.toLowerCase().includes('arduino'))
    );

    if (arduinoPort) {
      console.log(`Auto-connecting to Arduino on ${arduinoPort.path}...`);
      connectToPort(arduinoPort.path);
    } else {
      console.log('No Arduino found. Waiting for manual connection from frontend.');
    }
  } catch (err) {
    console.error('Error auto-connecting:', err);
  }
}

// Connect to a specific port
function connectToPort(portPath) {
  if (currentPort && currentPort.isOpen) {
    console.log('Closing existing port first...');
    currentPort.close();
  }

  console.log(`Opening serial port: ${portPath} at 115200 baud`);
  currentPort = new SerialPort({
    path: portPath,
    baudRate: 115200,
    autoOpen: false
  });

  currentParser = currentPort.pipe(new ReadlineParser({ delimiter: '\r\n' }));

  currentPort.open((err) => {
    if (err) {
      console.error(`Error opening port ${portPath}:`, err.message);
      lastKnownStatus.connected = false;
      broadcast('status', lastKnownStatus);
      return;
    }
    console.log(`Port ${portPath} opened successfully.`);
    lastKnownStatus.connected = true;
    lastKnownStatus.portName = portPath;
    broadcast('status', lastKnownStatus);
  });

  currentParser.on('data', (line) => {
    if (line.startsWith('STATUS_JSON:')) {
      try {
        const jsonStr = line.substring(12);
        const data = JSON.parse(jsonStr);
        
        lastKnownStatus = {
          ...lastKnownStatus,
          ...data,
          connected: true,
          portName: portPath
        };
        
        broadcast('status', lastKnownStatus);
      } catch (e) {
        console.error('Failed to parse status JSON from Arduino:', e.message, line);
      }
    } else {
      console.log(`[Arduino] ${line}`);
      broadcast('log', line);
    }
  });

  currentPort.on('close', () => {
    console.log('Serial port closed.');
    lastKnownStatus.connected = false;
    lastKnownStatus.portName = null;
    broadcast('status', lastKnownStatus);
  });

  currentPort.on('error', (err) => {
    console.error('Serial port error:', err.message);
    lastKnownStatus.connected = false;
    broadcast('status', lastKnownStatus);
  });
}

// Send helper
function sendSerial(command) {
  if (currentPort && currentPort.isOpen) {
    console.log(`Sending serial command: ${command}`);
    currentPort.write(command + '\n', (err) => {
      if (err) {
        console.error(`Error sending command "${command}":`, err.message);
      }
    });
    return true;
  }
  return false;
}

// API Endpoints
app.get('/api/ports', async (req, res) => {
  try {
    const ports = await SerialPort.list();
    res.json(ports);
  } catch (err) {
    res.status(500).json({ error: err.message });
  }
});

app.post('/api/connect', (req, res) => {
  const { path } = req.body;
  if (!path) {
    return res.status(400).json({ error: 'Port path is required' });
  }
  connectToPort(path);
  res.json({ message: `Connecting to ${path}...` });
});

app.post('/api/disconnect', (req, res) => {
  if (currentPort && currentPort.isOpen) {
    currentPort.close((err) => {
      if (err) {
        return res.status(500).json({ error: err.message });
      }
      res.json({ message: 'Disconnected successfully' });
    });
  } else {
    res.status(400).json({ error: 'No active connection' });
  }
});

// Operations API
app.post('/api/start', (req, res) => {
  if (sendSerial('START')) {
    res.json({ message: 'Start command sent' });
  } else {
    res.status(400).json({ error: 'Arduino not connected via USB' });
  }
});

app.post('/api/stop', (req, res) => {
  if (sendSerial('STOP')) {
    res.json({ message: 'Stop command sent' });
  } else {
    res.status(400).json({ error: 'Arduino not connected via USB' });
  }
});

app.post('/api/reset_laps', (req, res) => {
  if (sendSerial('RESET_LAPS')) {
    res.json({ message: 'Reset Laps command sent' });
  } else {
    res.status(400).json({ error: 'Arduino not connected via USB' });
  }
});

app.post('/api/config', (req, res) => {
  const { areaLength, areaWidth, strokeSize, eSteps, turnSteps90, maxSpeed, forceAP } = req.body;
  const forceAPVal = forceAP !== undefined ? forceAP : 0;
  const cmd = `CONFIG:${areaLength}:${areaWidth}:${strokeSize}:${eSteps}:${turnSteps90}:${maxSpeed}:${forceAPVal}`;
  if (sendSerial(cmd)) {
    res.json({ message: 'Configuration sent' });
  } else {
    res.status(400).json({ error: 'Arduino not connected via USB' });
  }
});

app.post('/api/jog', (req, res) => {
  const { motor, steps } = req.body;
  if (!motor || !steps) {
    return res.status(400).json({ error: 'Motor (X,Y,Z) and Steps are required' });
  }
  const cmd = `JOG:${motor}:${steps}`;
  if (sendSerial(cmd)) {
    res.json({ message: `Jog command sent: ${cmd}` });
  } else {
    res.status(400).json({ error: 'Arduino not connected via USB' });
  }
});

app.post('/api/steer', (req, res) => {
  const { direction, state } = req.body; // direction: 'L' or 'R', state: 1 or 0
  const cmd = `STEER:${direction}:${state}`;
  if (sendSerial(cmd)) {
    res.json({ message: `Steer command sent: ${cmd}` });
  } else {
    res.status(400).json({ error: 'Arduino not connected via USB' });
  }
});

app.post('/api/wifi', (req, res) => {
  const { ssid, password } = req.body;
  if (!ssid) {
    return res.status(400).json({ error: 'SSID is required' });
  }
  const cmd = `WIFI:${ssid}:${password}`;
  if (sendSerial(cmd)) {
    res.json({ message: 'Wi-Fi credentials sent to Arduino' });
  } else {
    res.status(400).json({ error: 'Arduino not connected via USB' });
  }
});

app.post('/api/reset', (req, res) => {
  if (sendSerial('RESET')) {
    res.json({ message: 'Reset command sent to Arduino' });
  } else {
    res.status(400).json({ error: 'Arduino not connected via USB' });
  }
});

app.post('/api/clear', (req, res) => {
  if (sendSerial('CLEAR')) {
    res.json({ message: 'Clear config command sent to Arduino' });
  } else {
    res.status(400).json({ error: 'Arduino not connected via USB' });
  }
});

app.get('/api/status', (req, res) => {
  res.json(lastKnownStatus);
});

// Start the server
const PORT = process.env.PORT || 3001;
server.listen(PORT, () => {
  console.log(`Server listening on port ${PORT}`);
  autoConnect();
});
