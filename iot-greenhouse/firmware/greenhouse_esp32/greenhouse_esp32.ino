// Greenhouse controller — ESP32 side (sensors, web dashboard, UART link to the Nano).
// Hardened revision. Targets the Arduino-ESP32 core 2.x / 3.x and the Adafruit DHT library.
// Requires secrets.h (copy secrets.example.h). Credentials are no longer in the source.
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include "DHT.h"
#include "secrets.h"

// ---------------------------------------------------------------- Pins
constexpr uint8_t DHT_PIN     = 4;
constexpr uint8_t MQ_PIN      = 34;   // ADC1 only: ADC2 is unusable while Wi-Fi is on
constexpr uint8_t LDR_PIN     = 35;
constexpr uint8_t SOIL_PIN    = 32;
constexpr uint8_t WATER_PIN   = 33;
constexpr uint8_t FLAME_PIN   = 27;   // active LOW
constexpr uint8_t BUZZER_PIN  = 26;
constexpr uint8_t PIR_PIN     = 25;   // active HIGH
constexpr int8_t  NANO_TX_PIN = 17;   // UART2 TX -> Nano RX0

// ---------------------------------------------------------------- Calibration & rules
constexpr int   ADC_MAX            = 4095;
constexpr bool  INVERT_LDR         = true;
constexpr int   SOIL_DRY_RAW       = 3200;
constexpr int   SOIL_WET_RAW       = 1400;
constexpr int   WATER_EMPTY_RAW    = 0;
constexpr int   WATER_FULL_RAW     = 2200;
constexpr int   GAS_ON_RAW         = 2000;   // alarm + ventilation on
constexpr int   GAS_OFF_RAW        = 1700;   // ventilation off (hysteresis)
constexpr float TEMP_ON_C          = 30.5f;
constexpr float TEMP_OFF_C         = 28.5f;
constexpr int   SOIL_PUMP_ON_PCT   = 30;
constexpr int   SOIL_PUMP_OFF_PCT  = 38;
constexpr int   TANK_MIN_PCT       = 15;     // dry-run protection
constexpr int   VENT_OPEN_DEG      = 90;
constexpr int   VENT_CLOSED_DEG    = 0;
constexpr int   TEMP_INVALID       = -127;   // UART sentinel: DHT read failed

// ---------------------------------------------------------------- Timing
constexpr uint32_t SAMPLE_INTERVAL_MS = 2000;            // DHT11 must not be read faster than 1 Hz
constexpr uint32_t MUTE_MAX_MS        = 10UL * 60 * 1000; // a mute can never outlive 10 minutes
constexpr uint32_t BEEP_FIRE_MS       = 150;
constexpr uint32_t BEEP_GAS_MS        = 400;
constexpr uint16_t BUZZER_HZ          = 2500;

// ---------------------------------------------------------------- Network
constexpr uint8_t AP_CHANNEL        = 1;
constexpr uint8_t AP_MAX_CLIENTS    = 4;
constexpr size_t  MIN_SECRET_LEN    = 12;
const char* const MDNS_NAME         = "greenhouse";
const char* const CSRF_HEADER       = "X-Greenhouse-Csrf";

// ---------------------------------------------------------------- State
struct Snapshot {
  bool  dhtOk = false;
  float tempC = 0, humPct = 0;
  int   soilRaw = 0, soilPct = 0;
  int   waterRaw = 0, waterPct = 0;
  int   lightRaw = 0, lightPct = 0;
  int   gasRaw = 0, gasPct = 0;
  bool  gasHigh = false, fire = false, motion = false;
};

struct Actuators {
  bool pump = false;
  bool fan  = false;
  int  servoDeg = VENT_CLOSED_DEG;
};

DHT       dht(DHT_PIN, DHT11);
WebServer server(80);

Snapshot  snap;
Actuators act;
bool      autoMode    = true;
bool      alarmMuted  = false;
uint32_t  mutedAtMs   = 0;
uint32_t  lastSampleMs = 0;
bool      buzzerOn    = false;

// ---------------------------------------------------------------- Dashboard HTML
// Changes from the original page: POST with an anti-CSRF header for every state change,
// response status checks, textContent instead of innerHTML/innerText, a mute state that comes
// from the server, and polls that never overlap.
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Greenhouse Control &amp; Telemetry</title>
  <style>
    :root {
      --bg: #0d1117; --card: #161b22; --border: #30363d; --text: #e6edf3;
      --muted: #8b949e; --green: #3fb950; --blue: #58a6ff; --amber: #d29922;
      --red: #f85149; --purple: #bc8cff; --cyan: #39c5cf;
    }
    * { box-sizing: border-box; }
    body { background: var(--bg); color: var(--text); font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; margin: 0; padding: 20px; }
    .topbar { display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center; gap: 12px; background: var(--card); border: 1px solid var(--border); border-radius: 10px; padding: 14px 20px; margin-bottom: 18px; }
    .title-group h1 { font-size: 1.25rem; margin: 0; color: var(--blue); }
    .title-group span { font-size: 0.82rem; color: var(--muted); }
    .btn-group { display: flex; flex-wrap: wrap; gap: 10px; }
    button { background: #21262d; color: var(--text); border: 1px solid var(--border); padding: 8px 14px; border-radius: 8px; font-size: 0.88rem; font-weight: 600; cursor: pointer; transition: 0.15s; }
    button:hover { background: #30363d; border-color: #8b949e; }
    button.primary { background: #1f6feb; border-color: #388bfd; color: #fff; }
    button.active-green { background: rgba(63, 185, 80, 0.2); border-color: var(--green); color: var(--green); }
    button.warn { background: rgba(210, 153, 34, 0.18); border-color: var(--amber); color: var(--amber); }
    button.danger { background: rgba(248, 81, 73, 0.18); border-color: var(--red); color: var(--red); }
    button:disabled { opacity: 0.45; cursor: not-allowed; }
    .actuator-bar { background: var(--card); border: 1px solid var(--border); border-radius: 10px; padding: 16px 20px; margin-bottom: 18px; }
    .act-header { display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center; gap: 10px; margin-bottom: 14px; }
    .act-header h2 { font-size: 1.02rem; margin: 0; color: var(--green); }
    .act-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(220px, 1fr)); gap: 14px; }
    .act-card { background: #0d1117; border: 1px solid var(--border); border-radius: 8px; padding: 12px 14px; display: flex; flex-direction: column; gap: 8px; }
    .act-row { display: flex; justify-content: space-between; align-items: center; }
    input[type=range] { width: 100%; accent-color: var(--blue); }
    .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(210px, 1fr)); gap: 14px; margin-bottom: 18px; }
    .window { background: var(--card); border: 1px solid var(--border); border-radius: 10px; padding: 16px; display: flex; flex-direction: column; justify-content: space-between; }
    .window.alert { border-color: var(--red); box-shadow: 0 0 12px rgba(248,81,73,0.25); }
    .window.warn { border-color: var(--amber); }
    .window.info { border-color: var(--blue); }
    .win-header { display: flex; justify-content: space-between; align-items: center; font-size: 0.82rem; color: var(--muted); text-transform: uppercase; letter-spacing: 0.5px; margin-bottom: 10px; }
    .badge { padding: 2px 8px; border-radius: 12px; font-size: 0.72rem; font-weight: 700; background: rgba(63, 185, 80, 0.15); color: var(--green); }
    .badge.warn { background: rgba(210, 153, 34, 0.18); color: var(--amber); }
    .badge.alert { background: rgba(248, 81, 73, 0.2); color: var(--red); }
    .badge.info { background: rgba(88, 166, 255, 0.18); color: var(--blue); }
    .win-value { font-size: 2rem; font-weight: 700; margin: 4px 0 8px 0; font-variant-numeric: tabular-nums; }
    .win-sub { font-size: 0.8rem; color: var(--muted); }
    .bar-bg { width: 100%; height: 6px; background: #21262d; border-radius: 4px; overflow: hidden; margin-top: 8px; }
    .bar-fill { height: 100%; width: 0%; transition: width 0.4s ease; }
    .plotter-window { background: var(--card); border: 1px solid var(--border); border-radius: 10px; padding: 18px; }
    .plotter-header { display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center; gap: 10px; margin-bottom: 12px; }
    .plotter-header h2 { font-size: 1.05rem; margin: 0; }
    .legend { display: flex; flex-wrap: wrap; gap: 8px; }
    .legend-btn { display: flex; align-items: center; gap: 6px; padding: 4px 10px; font-size: 0.78rem; border-radius: 16px; background: #21262d; border: 1px solid var(--border); }
    .legend-btn.off { opacity: 0.4; }
    .dot { width: 10px; height: 10px; border-radius: 50%; display: inline-block; }
    canvas { width: 100%; height: 280px; background: #0d1117; border: 1px solid var(--border); border-radius: 8px; display: block; }
    .modal-backdrop { display: none; position: fixed; inset: 0; background: rgba(0,0,0,0.75); z-index: 100; justify-content: center; align-items: center; padding: 16px; }
    .modal-backdrop.open { display: flex; }
    .modal { background: var(--card); border: 1px solid var(--border); border-radius: 12px; max-width: 820px; width: 100%; max-height: 85vh; overflow-y: auto; padding: 22px; }
    .modal-header { display: flex; justify-content: space-between; align-items: center; border-bottom: 1px solid var(--border); padding-bottom: 12px; margin-bottom: 16px; }
    .modal-header h2 { margin: 0; font-size: 1.15rem; color: var(--blue); }
    table { width: 100%; border-collapse: collapse; font-size: 0.84rem; margin-bottom: 16px; }
    th, td { text-align: left; padding: 8px 10px; border-bottom: 1px solid var(--border); }
    th { color: var(--blue); background: #0d1117; }
    code { background: #21262d; padding: 2px 6px; border-radius: 4px; font-size: 0.82rem; }
  </style>
</head>
<body>
  <div class="topbar">
    <div class="title-group">
      <h1>GREENHOUSE // Telemetry &amp; Actuator Control</h1>
      <span id="connStatus">Connecting to ESP32...</span>
    </div>
    <div class="btn-group">
      <button class="primary" onclick="openDatasheet()">Datasheet &amp; Pinout</button>
      <button id="muteBtn" onclick="toggleMute()">Mute Buzzer</button>
      <button onclick="clearGraph()">Clear Graph</button>
    </div>
  </div>

  <div class="actuator-bar">
    <div class="act-header">
      <h2>Actuator Controller (Arduino Nano via UART)</h2>
      <button id="modeBtn" class="active-green" onclick="toggleMode()">Mode: AUTO (Smart Rules)</button>
    </div>
    <div class="act-grid">
      <div class="act-card">
        <div class="act-row"><strong>Water Pump (Relay 1)</strong><span class="badge" id="badge-pump">OFF</span></div>
        <button id="btn-pump" onclick="togglePump()" disabled>Toggle Pump</button>
        <span class="win-sub">Auto: Soil &lt; 30% (OFF &ge; 38%). Always blocked if Tank &lt; 15%</span>
      </div>
      <div class="act-card">
        <div class="act-row"><strong>Ventilation Fan (Relay 2)</strong><span class="badge" id="badge-fan">OFF</span></div>
        <button id="btn-fan" onclick="toggleFan()" disabled>Toggle Fan</button>
        <span class="win-sub">Auto: Temp &gt; 30.5°C or Gas &gt; 2000. Always OFF on fire</span>
      </div>
      <div class="act-card">
        <div class="act-row"><strong>Roof Vent Servo (D9)</strong><span class="badge info" id="badge-servo">0°</span></div>
        <input type="range" id="slider-servo" min="0" max="180" value="0" onchange="setServo(this.value)" disabled>
        <span class="win-sub">Auto: Opens to 90° when hot/gassy. Always closed on fire</span>
      </div>
    </div>
  </div>

  <div class="grid">
    <div class="window" id="win-temp">
      <div class="win-header"><span>Temperature</span><span class="badge" id="badge-temp">DHT11</span></div>
      <div class="win-value" id="val-temp">-- °C</div>
      <div class="win-sub">Range: 0°C – 50°C (±2°C)</div>
      <div class="bar-bg"><div class="bar-fill" id="bar-temp" style="background:var(--red);"></div></div>
    </div>
    <div class="window" id="win-hum">
      <div class="win-header"><span>Humidity</span><span class="badge" id="badge-hum">DHT11</span></div>
      <div class="win-value" id="val-hum">-- %</div>
      <div class="win-sub">Range: 20% – 80% (±5%)</div>
      <div class="bar-bg"><div class="bar-fill" id="bar-hum" style="background:var(--blue);"></div></div>
    </div>
    <div class="window" id="win-soil">
      <div class="win-header"><span>Soil Moisture</span><span class="badge" id="badge-soil">--</span></div>
      <div class="win-value" id="val-soil">-- %</div>
      <div class="win-sub" id="sub-soil">Raw ADC: --</div>
      <div class="bar-bg"><div class="bar-fill" id="bar-soil" style="background:var(--green);"></div></div>
    </div>
    <div class="window" id="win-water">
      <div class="win-header"><span>Water Tank Level</span><span class="badge" id="badge-water">--</span></div>
      <div class="win-value" id="val-water">-- %</div>
      <div class="win-sub" id="sub-water">Raw ADC: --</div>
      <div class="bar-bg"><div class="bar-fill" id="bar-water" style="background:var(--cyan);"></div></div>
    </div>
    <div class="window" id="win-light">
      <div class="win-header"><span>Light Intensity</span><span class="badge" id="badge-light">--</span></div>
      <div class="win-value" id="val-light">-- %</div>
      <div class="win-sub" id="sub-light">Raw ADC: --</div>
      <div class="bar-bg"><div class="bar-fill" id="bar-light" style="background:var(--amber);"></div></div>
    </div>
    <div class="window" id="win-gas">
      <div class="win-header"><span>Gas / Air Quality</span><span class="badge" id="badge-gas">--</span></div>
      <div class="win-value" id="val-gas">-- %</div>
      <div class="win-sub" id="sub-gas">Raw ADC: -- / 4095</div>
      <div class="bar-bg"><div class="bar-fill" id="bar-gas" style="background:var(--purple);"></div></div>
    </div>
    <div class="window" id="win-pir">
      <div class="win-header"><span>Motion (PIR)</span><span class="badge" id="badge-pir">--</span></div>
      <div class="win-value" id="val-pir">--</div>
      <div class="win-sub">GPIO 25 (Active HIGH)</div>
    </div>
    <div class="window" id="win-fire">
      <div class="win-header"><span>Flame / Fire</span><span class="badge" id="badge-fire">--</span></div>
      <div class="win-value" id="val-fire">--</div>
      <div class="win-sub">GPIO 27 (Active LOW)</div>
    </div>
  </div>

  <div class="plotter-window">
    <div class="plotter-header">
      <h2>Live Sensor Graph Plotter (Last 60 Samples)</h2>
      <div class="legend" id="legend"></div>
    </div>
    <canvas id="chart"></canvas>
  </div>

  <div class="modal-backdrop" id="datasheetModal" onclick="if(event.target===this)closeDatasheet()">
    <div class="modal">
      <div class="modal-header">
        <h2>Greenhouse Master Pinout &amp; Multi-Board Architecture</h2>
        <button onclick="closeDatasheet()">Close [X]</button>
      </div>
      <table>
        <thead>
          <tr><th>Board</th><th>Pin</th><th>Component</th><th>Details / Logic</th></tr>
        </thead>
        <tbody>
          <tr><td><strong>ESP32</strong></td><td><code>GPIO 4</code></td><td>DHT11 Temp/Hum</td><td>3.3V Digital</td></tr>
          <tr><td><strong>ESP32</strong></td><td><code>GPIO 34 / 35</code></td><td>MQ Gas / LDR Light</td><td>ADC1 Analog (0–4095)</td></tr>
          <tr><td><strong>ESP32</strong></td><td><code>GPIO 32 / 33</code></td><td>Soil / Water Level</td><td>ADC1 Analog (0–100%)</td></tr>
          <tr><td><strong>ESP32</strong></td><td><code>GPIO 25 / 27</code></td><td>PIR Motion / IR Flame</td><td>PIR Active-HIGH, Flame Active-LOW</td></tr>
          <tr><td><strong>ESP32</strong></td><td><code>GPIO 26</code></td><td>Emergency Buzzer</td><td>2500Hz Tone on Fire or Gas &gt; 2000</td></tr>
          <tr><td><strong>ESP32</strong></td><td><code>GPIO 17 (TX2)</code></td><td>UART TX (9600 baud)</td><td>8-field CSV + <code>ACT:</code> frames with <code>*XX</code> XOR checksum to Nano <code>RX0 (D0)</code></td></tr>
          <tr><td><strong>Arduino Nano</strong></td><td><code>D6</code></td><td>Relay 1 (Water Pump)</td><td>Active-LOW 5V Relay, fails OFF if link lost</td></tr>
          <tr><td><strong>Arduino Nano</strong></td><td><code>D8</code></td><td>Relay 2 (Ventilation Fan)</td><td>Active-LOW 5V Relay, fails OFF if link lost</td></tr>
          <tr><td><strong>Arduino Nano</strong></td><td><code>D9 (PWM)</code></td><td>Roof Vent Servo</td><td>50Hz PWM (Auto-detaches after 500ms)</td></tr>
          <tr><td><strong>Arduino Nano</strong></td><td><code>D12,11,5,4,3,2</code></td><td>16x2 Parallel LCD</td><td>4-Bit Mode (4-page rotating display)</td></tr>
        </tbody>
      </table>
    </div>
  </div>

  <script>
    const MAX_POINTS = 60;
    const POLL_MS = 2000;
    const REQUEST_TIMEOUT_MS = 4000;
    const seriesConfig = [
      { key: 'temp',  label: 'Temp (°C)',    color: '#f85149', visible: true },
      { key: 'hum',   label: 'Humidity (%)', color: '#58a6ff', visible: true },
      { key: 'soil',  label: 'Soil (%)',     color: '#3fb950', visible: true },
      { key: 'water', label: 'Water (%)',    color: '#39c5cf', visible: true },
      { key: 'light', label: 'Light (%)',    color: '#d29922', visible: true },
      { key: 'gas',   label: 'Gas (%)',      color: '#bc8cff', visible: true }
    ];
    let history = [];
    let curPump = false, curFan = false;
    const $ = id => document.getElementById(id);

    // Build the legend with DOM APIs, not innerHTML (no markup injection, even from config).
    seriesConfig.forEach(s => {
      const btn = document.createElement('button');
      btn.className = 'legend-btn';
      const dot = document.createElement('span');
      dot.className = 'dot';
      dot.style.background = s.color;
      btn.append(dot, document.createTextNode(s.label));
      btn.onclick = () => { s.visible = !s.visible; btn.classList.toggle('off', !s.visible); drawChart(); };
      $('legend').appendChild(btn);
    });

    function openDatasheet()  { $('datasheetModal').classList.add('open'); }
    function closeDatasheet() { $('datasheetModal').classList.remove('open'); }
    function clearGraph()     { history = []; drawChart(); }

    async function request(path, opts = {}) {
      const ctrl = new AbortController();
      const timer = setTimeout(() => ctrl.abort(), REQUEST_TIMEOUT_MS);
      try {
        const res = await fetch(path, { credentials: 'same-origin', cache: 'no-store', signal: ctrl.signal, ...opts });
        if (!res.ok) throw new Error(path + ' -> HTTP ' + res.status);
        return res;
      } finally { clearTimeout(timer); }
    }

    // State-changing calls: POST plus a custom header. A cross-site page cannot add this header
    // without a CORS preflight, and the device never approves one, so CSRF is blocked.
    async function post(path, params) {
      return request(path, {
        method: 'POST',
        headers: { 'Content-Type': 'application/x-www-form-urlencoded', 'X-Greenhouse-Csrf': '1' },
        body: new URLSearchParams(params).toString()
      });
    }

    function renderMute(muted) {
      const btn = $('muteBtn');
      btn.textContent = muted ? 'Unmute Buzzer' : 'Mute Buzzer';
      btn.classList.toggle('danger', muted);
    }

    async function toggleMute() {
      try { renderMute((await (await post('/mute', {})).text()) === 'MUTED'); }
      catch (e) { $('connStatus').textContent = 'Mute failed: ' + e.message; }
    }

    async function sendActuatorCmd(params) {
      try { await post('/act', params); }
      catch (e) { $('connStatus').textContent = 'Command rejected: ' + e.message; }
      pollOnce();
    }
    function toggleMode() { sendActuatorCmd({ toggleMode: '1' }); }
    function togglePump() { sendActuatorCmd({ pump: curPump ? '0' : '1' }); }
    function toggleFan()  { sendActuatorCmd({ fan:  curFan  ? '0' : '1' }); }
    function setServo(v)  { sendActuatorCmd({ servo: String(v) }); }

    function drawChart() {
      const canvas = $('chart');
      const dpr = window.devicePixelRatio || 1;
      const rect = canvas.getBoundingClientRect();
      canvas.width = rect.width * dpr;
      canvas.height = rect.height * dpr;
      const ctx = canvas.getContext('2d');
      ctx.scale(dpr, dpr);

      const w = rect.width, h = rect.height;
      const padL = 38, padR = 14, padT = 16, padB = 26;
      const plotW = w - padL - padR, plotH = h - padT - padB;
      ctx.clearRect(0, 0, w, h);

      ctx.strokeStyle = '#21262d'; ctx.fillStyle = '#8b949e'; ctx.font = '11px monospace'; ctx.lineWidth = 1;
      for (let v = 0; v <= 100; v += 25) {
        const y = padT + plotH - (v / 100) * plotH;
        ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(padL + plotW, y); ctx.stroke();
        ctx.fillText(v, 8, y + 4);
      }
      if (history.length < 2) { ctx.fillText('Collecting live data points...', padL + 16, padT + plotH / 2); return; }

      seriesConfig.forEach(s => {
        if (!s.visible) return;
        ctx.strokeStyle = s.color; ctx.lineWidth = 2; ctx.beginPath();
        let penDown = false;   // restart the line after a gap (e.g. DHT error) instead of joining across it
        history.forEach((pt, idx) => {
          const val = pt[s.key];
          if (val === null || !Number.isFinite(val)) { penDown = false; return; }
          const clamped = Math.max(0, Math.min(100, val));
          const x = padL + (idx / (MAX_POINTS - 1)) * plotW;
          const y = padT + plotH - (clamped / 100) * plotH;
          if (!penDown) { ctx.moveTo(x, y); penDown = true; } else ctx.lineTo(x, y);
        });
        ctx.stroke();
      });

      ctx.fillStyle = '#8b949e';
      ctx.fillText(history[0].time, padL, h - 6);
      const last = history[history.length - 1];
      const lastX = padL + ((history.length - 1) / (MAX_POINTS - 1)) * plotW - 45;
      ctx.fillText(last.time, Math.max(padL + 60, lastX), h - 6);
    }

    function setWindowState(winId, badgeId, text, state) {
      $(winId).className = 'window' + (state ? ' ' + state : '');
      const badge = $(badgeId);
      badge.className = 'badge' + (state ? ' ' + state : '');
      badge.textContent = text;
    }
    function pct(v) { return Math.max(0, Math.min(100, Number(v) || 0)) + '%'; }

    function render(d) {
      const now = new Date().toLocaleTimeString();
      $('connStatus').textContent = `Connected • Last updated ${now}`;

      const modeBtn = $('modeBtn');
      modeBtn.textContent = d.autoMode ? 'Mode: AUTO (Smart Rules)' : 'Mode: MANUAL (Override)';
      modeBtn.className = d.autoMode ? 'active-green' : 'warn';
      $('btn-pump').disabled = d.autoMode;
      $('btn-fan').disabled = d.autoMode;
      $('slider-servo').disabled = d.autoMode;
      renderMute(d.alarmMuted);

      curPump = d.pumpOn; curFan = d.fanOn;
      $('badge-pump').textContent = d.pumpOn ? 'RUNNING' : 'OFF';
      $('badge-pump').className = d.pumpOn ? 'badge info' : 'badge';
      $('badge-fan').textContent = d.fanOn ? 'RUNNING' : 'OFF';
      $('badge-fan').className = d.fanOn ? 'badge info' : 'badge';
      $('badge-servo').textContent = d.servoAngle + '°';
      if (d.autoMode) $('slider-servo').value = d.servoAngle;

      if (d.dhtOk) {
        $('val-temp').textContent = d.temp.toFixed(1) + ' °C';
        $('bar-temp').style.width = pct((d.temp / 50) * 100);
        setWindowState('win-temp', 'badge-temp', d.temp > 30 ? 'HIGH' : 'OK', d.temp > 30 ? 'warn' : '');
        $('val-hum').textContent = d.hum.toFixed(1) + ' %';
        $('bar-hum').style.width = pct(d.hum);
        setWindowState('win-hum', 'badge-hum', 'OK', '');
      } else {
        $('val-temp').textContent = 'ERR';
        $('val-hum').textContent = 'ERR';
        setWindowState('win-temp', 'badge-temp', 'CHECK WIRING', 'alert');
        setWindowState('win-hum', 'badge-hum', 'CHECK WIRING', 'alert');
      }

      $('val-soil').textContent = d.soil + ' %';
      $('sub-soil').textContent = `Raw ADC: ${d.soilRaw}`;
      $('bar-soil').style.width = pct(d.soil);
      setWindowState('win-soil', 'badge-soil', d.soilLabel, d.soil < 30 ? 'warn' : '');

      $('val-water').textContent = d.water + ' %';
      $('sub-water').textContent = `Raw ADC: ${d.waterRaw}`;
      $('bar-water').style.width = pct(d.water);
      setWindowState('win-water', 'badge-water', d.waterLabel, d.water < 30 ? 'warn' : '');

      $('val-light').textContent = d.light + ' %';
      $('sub-light').textContent = `Raw ADC: ${d.lightRaw}`;
      $('bar-light').style.width = pct(d.light);
      setWindowState('win-light', 'badge-light', d.lightLabel, '');

      $('val-gas').textContent = d.gas + ' %';
      $('sub-gas').textContent = `Raw ADC: ${d.gasRaw} / 4095`;
      $('bar-gas').style.width = pct(d.gas);
      setWindowState('win-gas', 'badge-gas', d.gasHigh ? 'HIGH!' : 'NORMAL', d.gasHigh ? 'warn' : '');

      $('val-pir').textContent = d.motion ? 'DETECTED' : 'CLEAR';
      setWindowState('win-pir', 'badge-pir', d.motion ? 'ACTIVE' : 'IDLE', d.motion ? 'info' : '');

      $('val-fire').textContent = d.fire ? 'DETECTED!' : 'CLEAR';
      setWindowState('win-fire', 'badge-fire', d.fire ? 'EMERGENCY' : 'SAFE', d.fire ? 'alert' : '');

      history.push({ time: now, temp: d.dhtOk ? d.temp : null, hum: d.dhtOk ? d.hum : null,
                     soil: d.soil, water: d.water, light: d.light, gas: d.gas });
      if (history.length > MAX_POINTS) history.shift();
      drawChart();
    }

    async function pollOnce() {
      try { render(await (await request('/json')).json()); }
      catch (e) { $('connStatus').textContent = 'Disconnected • Retrying...'; }
    }

    // Chained timeout instead of setInterval: a slow response can never stack up parallel polls.
    async function pollLoop() { await pollOnce(); setTimeout(pollLoop, POLL_MS); }

    window.addEventListener('resize', drawChart);
    pollLoop();
  </script>
</body>
</html>
)rawliteral";

// ---------------------------------------------------------------- Helpers
int toPercent(int raw, int raw0, int raw100) {
  if (raw0 == raw100) return 0;   // map() divides by (raw100 - raw0)
  long p = map(raw, raw0, raw100, 0, 100);
  return (int)constrain(p, 0L, 100L);
}

bool secretOk(const char* s) {
  // Rejects empty, short and well-known placeholder secrets.
  return s != nullptr && strlen(s) >= MIN_SECRET_LEN &&
         strcmp(s, "12345678") != 0 && strcmp(s, "YOUR_WIFI_PASSWORD") != 0;
}

// ---------------------------------------------------------------- Sensing (single source of truth)
// The original code read every sensor (including the 1 Hz-limited DHT11) separately in /json, in
// the UART tick, in /act and in the buzzer. Different readings then drove the same decisions.
// Everything now comes from one snapshot taken every SAMPLE_INTERVAL_MS.
void sampleSensors() {
  float h = dht.readHumidity();
  float t = dht.readTemperature();
  snap.dhtOk = !(isnan(h) || isnan(t));
  if (snap.dhtOk) { snap.tempC = t; snap.humPct = h; }

  snap.soilRaw  = analogRead(SOIL_PIN);
  snap.soilPct  = toPercent(snap.soilRaw, SOIL_DRY_RAW, SOIL_WET_RAW);
  snap.waterRaw = analogRead(WATER_PIN);
  snap.waterPct = toPercent(snap.waterRaw, WATER_EMPTY_RAW, WATER_FULL_RAW);
  snap.lightRaw = analogRead(LDR_PIN);
  snap.lightPct = INVERT_LDR ? toPercent(snap.lightRaw, ADC_MAX, 0) : toPercent(snap.lightRaw, 0, ADC_MAX);
  snap.gasRaw   = analogRead(MQ_PIN);
  snap.gasPct   = toPercent(snap.gasRaw, 0, ADC_MAX);
  snap.gasHigh  = snap.gasRaw > GAS_ON_RAW;
  snap.fire     = digitalRead(FLAME_PIN) == LOW;
  snap.motion   = digitalRead(PIR_PIN) == HIGH;
}

// ---------------------------------------------------------------- Control
void applyControl() {
  if (autoMode) {
    // Pump hysteresis: ON below 30 %, OFF at >= 38 %
    if (snap.soilPct < SOIL_PUMP_ON_PCT)        act.pump = true;
    else if (snap.soilPct >= SOIL_PUMP_OFF_PCT) act.pump = false;

    // Ventilation hysteresis: ON above 30.5 °C or gas > 2000; OFF below 28.5 °C and gas < 1700
    if ((snap.dhtOk && snap.tempC > TEMP_ON_C) || snap.gasHigh) {
      act.fan = true;  act.servoDeg = VENT_OPEN_DEG;
    } else if ((!snap.dhtOk || snap.tempC < TEMP_OFF_C) && snap.gasRaw < GAS_OFF_RAW) {
      act.fan = false; act.servoDeg = VENT_CLOSED_DEG;
    }
  }

  // Safety interlocks run in BOTH modes. In the original, MANUAL mode could run the pump with an
  // empty tank or run the fan during a fire, because the guards only existed inside the AUTO branch.
  if (snap.waterPct < TANK_MIN_PCT) act.pump = false;                     // dry-run protection
  if (snap.fire) { act.fan = false; act.servoDeg = VENT_CLOSED_DEG; }     // don't feed a fire oxygen
}

// ---------------------------------------------------------------- UART link
// Each line ends with "*XX" (XOR of the payload bytes, NMEA style), so the Nano can reject
// corrupted or partial lines instead of switching relays on garbage.
void sendFrame(const char* payload) {
  uint8_t cs = 0;
  for (const char* p = payload; *p; ++p) cs ^= (uint8_t)*p;
  char line[96];
  snprintf(line, sizeof line, "%s*%02X\n", payload, cs);
  Serial2.print(line);
}

void transmitToNano() {
  char buf[80];
  snprintf(buf, sizeof buf, "%d,%d,%d,%d,%d,%d,%d,%d",
           snap.dhtOk ? (int)lroundf(snap.tempC)  : TEMP_INVALID,
           snap.dhtOk ? (int)lroundf(snap.humPct) : 0,
           snap.soilPct, snap.waterPct, snap.gasRaw,
           snap.motion ? 1 : 0, snap.fire ? 1 : 0, snap.lightPct);
  sendFrame(buf);
  snprintf(buf, sizeof buf, "ACT:%d,%d,%d", act.pump ? 1 : 0, act.fan ? 1 : 0, act.servoDeg);
  sendFrame(buf);
}

// ---------------------------------------------------------------- Alarm
void setBuzzer(bool on) {
  if (on == buzzerOn) return;        // reconfigure the PWM only when the state changes
  buzzerOn = on;
  if (on) tone(BUZZER_PIN, BUZZER_HZ); else noTone(BUZZER_PIN);
}

void updateBuzzer() {
  // Read the flame pin and gas level live (cheap), so the alarm reacts within one loop pass,
  // not on the 2 s sample tick.
  bool fire  = digitalRead(FLAME_PIN) == LOW;
  bool gas   = analogRead(MQ_PIN) > GAS_ON_RAW;
  bool alarm = fire || gas;

  // A mute only silences the CURRENT event, and never for more than MUTE_MAX_MS. In the original,
  // one tap muted every future fire alarm until someone remembered to unmute.
  if (alarmMuted && (!alarm || millis() - mutedAtMs >= MUTE_MAX_MS)) alarmMuted = false;

  if (alarm && !alarmMuted) {
    uint32_t period = fire ? BEEP_FIRE_MS : BEEP_GAS_MS;
    setBuzzer(((millis() / period) % 2) == 0);
  } else {
    setBuzzer(false);
  }
}

// ---------------------------------------------------------------- HTTP
void addSecurityHeaders() {
  server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("X-Content-Type-Options", "nosniff");
  server.sendHeader("X-Frame-Options", "DENY");          // stops clickjacking of the control buttons
  server.sendHeader("Referrer-Policy", "no-referrer");
}

bool requireAuth() {
  // Digest auth: the password is never sent in clear over this plain-HTTP link.
  if (server.authenticate(WEB_USER, WEB_PASS)) return true;
  server.requestAuthentication(DIGEST_AUTH, "Greenhouse");
  return false;
}

bool requireCsrfHeader() {
  if (server.header(CSRF_HEADER) == "1") return true;
  addSecurityHeaders();
  server.send(403, "text/plain", "Forbidden");
  return false;
}

bool parseBit(const String& v, bool& out) {
  if (v == "1") { out = true;  return true; }
  if (v == "0") { out = false; return true; }
  return false;
}

bool parseAngle(const String& v, int& out) {
  // Strict: 1–3 ASCII digits only. String::toInt() would turn "abc" into 0 and close the vent.
  if (v.length() == 0 || v.length() > 3) return false;
  for (unsigned i = 0; i < v.length(); i++) if (!isDigit(v.charAt(i))) return false;
  int a = v.toInt();
  if (a < 0 || a > 180) return false;
  out = a;
  return true;
}

void handleRoot() {
  if (!requireAuth()) return;
  addSecurityHeaders();
  server.sendHeader("Content-Security-Policy",
    "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; "
    "connect-src 'self'; img-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'");
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleJson() {
  if (!requireAuth()) return;
  const char* soilLabel  = snap.soilPct < 30 ? "DRY!" : (snap.soilPct < 75 ? "MOIST" : "WET");
  const char* waterLabel = snap.waterPct < 10 ? "EMPTY!" : (snap.waterPct < 30 ? "LOW!" : "OK");
  const char* lightLabel = snap.lightPct > 65 ? "BRIGHT" : (snap.lightPct > 25 ? "MODERATE" : "DARK");

  // Fixed buffer + snprintf instead of ~25 String concatenations per request (heap fragmentation).
  char json[600];
  int n = snprintf(json, sizeof json,
    "{\"dhtOk\":%s,\"temp\":%.1f,\"hum\":%.1f,"
    "\"soil\":%d,\"soilRaw\":%d,\"soilLabel\":\"%s\","
    "\"water\":%d,\"waterRaw\":%d,\"waterLabel\":\"%s\","
    "\"light\":%d,\"lightRaw\":%d,\"lightLabel\":\"%s\","
    "\"gas\":%d,\"gasRaw\":%d,\"gasHigh\":%s,"
    "\"motion\":%s,\"fire\":%s,\"autoMode\":%s,\"alarmMuted\":%s,"
    "\"pumpOn\":%s,\"fanOn\":%s,\"servoAngle\":%d}",
    snap.dhtOk ? "true" : "false", snap.dhtOk ? snap.tempC : 0.0f, snap.dhtOk ? snap.humPct : 0.0f,
    snap.soilPct, snap.soilRaw, soilLabel,
    snap.waterPct, snap.waterRaw, waterLabel,
    snap.lightPct, snap.lightRaw, lightLabel,
    snap.gasPct, snap.gasRaw, snap.gasHigh ? "true" : "false",
    snap.motion ? "true" : "false", snap.fire ? "true" : "false",
    autoMode ? "true" : "false", alarmMuted ? "true" : "false",
    act.pump ? "true" : "false", act.fan ? "true" : "false", act.servoDeg);

  addSecurityHeaders();
  if (n < 0 || n >= (int)sizeof json) { server.send(500, "text/plain", "JSON overflow"); return; }
  server.send(200, "application/json", json);
}

void handleMute() {
  if (!requireAuth() || !requireCsrfHeader()) return;
  alarmMuted = !alarmMuted;
  if (alarmMuted) { mutedAtMs = millis(); setBuzzer(false); }
  addSecurityHeaders();
  server.send(200, "text/plain", alarmMuted ? "MUTED" : "ACTIVE");
}

void handleActuator() {
  if (!requireAuth() || !requireCsrfHeader()) return;
  addSecurityHeaders();

  // Validate everything first, then apply: a bad parameter must not leave a half-applied change.
  bool newMode = autoMode;
  if (server.hasArg("toggleMode")) newMode = !newMode;

  bool pump = act.pump, fan = act.fan; int servo = act.servoDeg;
  bool wantsManual = server.hasArg("pump") || server.hasArg("fan") || server.hasArg("servo");
  if ((server.hasArg("pump")  && !parseBit(server.arg("pump"), pump)) ||
      (server.hasArg("fan")   && !parseBit(server.arg("fan"), fan))   ||
      (server.hasArg("servo") && !parseAngle(server.arg("servo"), servo))) {
    server.send(400, "text/plain", "Invalid parameter");
    return;
  }
  if (wantsManual && newMode) {   // the original silently ignored these in AUTO mode
    server.send(409, "text/plain", "Switch to MANUAL first");
    return;
  }

  autoMode = newMode;
  if (!autoMode) { act.pump = pump; act.fan = fan; act.servoDeg = servo; }
  applyControl();     // interlocks may veto the request (e.g. pump with an empty tank)
  transmitToNano();
  server.send(200, "text/plain", "OK");
}

void handleNotFound() {
  addSecurityHeaders();
  server.send(404, "text/plain", "Not found");
}

// ---------------------------------------------------------------- Setup / loop
void setup() {
  Serial.begin(115200);
  Serial2.begin(9600, SERIAL_8N1, -1, NANO_TX_PIN);

  dht.begin();
  pinMode(FLAME_PIN, INPUT);
  pinMode(PIR_PIN, INPUT_PULLDOWN);
  pinMode(BUZZER_PIN, OUTPUT);
  noTone(BUZZER_PIN);

  if (!secretOk(WEB_PASS)) {
    // Fail closed: never serve actuator controls without a real password.
    Serial.println(F("FATAL: WEB_PASS missing or weak in secrets.h - web server disabled"));
  }

  WiFi.mode(WIFI_AP_STA);
  if (secretOk(AP_PASS)) {
    WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL, 0, AP_MAX_CLIENTS);
  } else {
    Serial.println(F("AP disabled: AP_PASS in secrets.h must be >= 12 chars and not a default"));
  }
  if (strlen(WIFI_SSID) > 0) {
    WiFi.setAutoReconnect(true);     // reconnects in the background. The original never retried
    WiFi.begin(WIFI_SSID, WIFI_PASS);  // and blocked boot for 10 s.
  }

  if (secretOk(WEB_PASS)) {
    if (MDNS.begin(MDNS_NAME)) MDNS.addService("http", "tcp", 80);
    const char* headerKeys[] = { CSRF_HEADER };
    server.collectHeaders(headerKeys, 1);
    server.on("/",     HTTP_GET,  handleRoot);
    server.on("/json", HTTP_GET,  handleJson);
    server.on("/mute", HTTP_POST, handleMute);     // state changes are POST-only
    server.on("/act",  HTTP_POST, handleActuator);
    server.onNotFound(handleNotFound);
    server.begin();
  }

  sampleSensors();
  applyControl();
  transmitToNano();
  lastSampleMs = millis();
}

void loop() {
  server.handleClient();
  updateBuzzer();

  if (millis() - lastSampleMs >= SAMPLE_INTERVAL_MS) {
    lastSampleMs = millis();
    sampleSensors();
    applyControl();
    transmitToNano();   // also the heartbeat for the Nano's link-loss failsafe
  }
}
