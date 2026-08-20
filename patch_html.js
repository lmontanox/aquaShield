const fs = require('fs');
let p = 'arduino/water_pressure/water_pressure.ino';
let content = fs.readFileSync(p, 'utf8');

let htmlCfg = `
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
  <div class="btn-grid" style="margin-top:12px;">
    <button onclick="saveCfg()" class="btn-start" style="grid-column: span 2;">Save Config</button>
  </div>
`;

let target = `  <div class="step-cfg">
    <span>E-Steps (Steps/cm):</span>
    <input type="number" id="eSteps" value="100" style="width: 80px; background:#21262d; color:#c9d1d9; border:1px solid rgba(255,255,255,0.1); padding:6px; border-radius:4px; outline:none;" />
  </div>`;

content = content.replace(target, target + '\n' + htmlCfg);

let saveCfgJs = `
function saveCfg() {
  const payload = {
    areaLength: parseFloat(document.getElementById('m-area-length').value),
    areaWidth: parseFloat(document.getElementById('m-area-width').value),
    strokeSize: parseFloat(document.getElementById('m-stroke-size').value),
    turnSteps90: parseInt(document.getElementById('m-turn-steps').value),
    eSteps: parseFloat(document.getElementById('eSteps').value)
  };
  fetch('/api/config', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(payload)
  }).then(r=>r.json()).then(d=>alert(d.message)).catch(e=>alert(e));
}
`;

content = content.replace('let isMovingF = false;', saveCfgJs + '\nlet isMovingF = false;');

// Sync values down when updateStatus fires
let syncJs = `
      if (d.areaLength) document.getElementById('m-area-length').value = d.areaLength;
      if (d.areaWidth) document.getElementById('m-area-width').value = d.areaWidth;
      if (d.strokeSize) document.getElementById('m-stroke-size').value = d.strokeSize;
      if (d.turnSteps90) document.getElementById('m-turn-steps').value = d.turnSteps90;
      if (d.eSteps) document.getElementById('eSteps').value = d.eSteps;
`;
content = content.replace(`if (d.robotY !== undefined) currentY = d.robotY;`, `if (d.robotY !== undefined) currentY = d.robotY;` + '\n' + syncJs);

fs.writeFileSync(p, content);
console.log('done!');
