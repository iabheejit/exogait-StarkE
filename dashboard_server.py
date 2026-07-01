#!/usr/bin/env python3
"""
Stark EXO — Live Dashboard Server (runs inside the App Lab container on UNO Q)

Serves a self-contained HTML dashboard on port 8080 and streams live EMG/effort/
servo/gait data to any browser on the same WiFi network.

  http://<board-ip>:8080   →  Stark EXO live dashboard (phone, Mac, anything)

Architecture:
  - HTTP GET /          → serve the embedded HTML/JS/CSS dashboard (no files needed)
  - WebSocket /ws       → push JSON telemetry at ~10 Hz to all connected browsers
  - Bridge.provide()    → receives emg_sample from the MCU sketch (same as main.py)
  - GaitPhaseClassifier → TFLite inference on buffered 11-ch EMG (falls back gracefully)

This file is deployed alongside main.py and replaces it for demo mode.
Run:
    python /app/dashboard_server.py
"""

import asyncio
import json
import os
import sys
import threading
import time
import weakref
from collections import deque
from datetime import datetime
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

# ── Bridge / controller ──────────────────────────────────────────────────────
from arduino.app_utils import Bridge, App
from effort_assist_controller import ExponentialAssistanceController

# ── Gait phase inference (optional — graceful fallback if model missing) ─────
try:
    from gait_inference_unoq import GaitPhaseClassifier, PHASE_NAMES
    _clf = None
    def get_clf():
        global _clf
        if _clf is None:
            try:
                _clf = GaitPhaseClassifier(single_channel_mode=True, infer_every_n=50)
            except Exception as e:
                print(f"[dashboard] gait model unavailable: {e}")
        return _clf
    GAIT_AVAILABLE = True
except ImportError:
    GAIT_AVAILABLE = False
    PHASE_NAMES = ["—"] * 8
    def get_clf(): return None

# ── WebSocket server ─────────────────────────────────────────────────────────
import websockets

WS_PORT = 8888  # 8080 is reserved by App Lab router on this board

# Connected WebSocket clients
_clients: "weakref.WeakSet" = weakref.WeakSet()
_clients_lock = threading.Lock()

# ── Shared state (written by Bridge thread, read by WS sender) ──────────────
_state = {
    "t": 0.0,
    "env": 0.0,
    "effort": 0.0,
    "zone": "minimal",
    "assist": 0,
    "servo": 0,
    "fatigue": "FRESH",
    "estop": False,
    "gait_phase": 0,
    "gait_phase_name": "—",
    "gait_conf": 0.0,
    "sample_count": 0,
    "delegate": "—",
}
_state_lock = threading.Lock()

# Ring buffers sent to clients for sparkline history (last 200 points)
_history = {
    "t":      deque(maxlen=200),
    "env":    deque(maxlen=200),
    "effort": deque(maxlen=200),
    "servo":  deque(maxlen=200),
    "gait":   deque(maxlen=200),
}
_t0 = time.monotonic()

# ── Controller ───────────────────────────────────────────────────────────────
_controller = ExponentialAssistanceController()
_controller.set_calibration(baseline=10, mvc=450)

_sample_count = 0
_last_send_time = 0.0
_SEND_INTERVAL = 1.0 / 50  # 50 Hz servo commands


def on_emg_sample(raw_signal, filtered, envelope):
    global _sample_count, _last_send_time
    raw_signal = float(raw_signal)
    envelope   = float(envelope)

    state = _controller.update(raw_signal, envelope)
    _sample_count += 1

    # Throttled servo command
    now = time.monotonic()
    if now - _last_send_time >= _SEND_INTERVAL:
        _last_send_time = now
        try:
            Bridge.notify("set_assistance", int(state.servo_command))
        except Exception:
            pass

    # Gait inference (single-channel replication mode — placeholder until 11-ch hardware)
    gait_phase, gait_conf, gait_name = 0, 0.0, "—"
    clf = get_clf()
    if clf is not None:
        result = clf.update(np.array([raw_signal], dtype=np.float32))
        if result is not None:
            gait_phase, gait_conf = result
            gait_name = PHASE_NAMES[gait_phase]

    ts = time.monotonic() - _t0
    with _state_lock:
        _state.update({
            "t":              ts,
            "env":            envelope,
            "effort":         round(state.effort_level, 3),
            "zone":           state.effort_zone,
            "assist":         int(state.assistance_ratio * 100),
            "servo":          int(state.servo_command),
            "fatigue":        state.fatigue_level.name,
            "estop":          state.emergency_stop,
            "gait_phase":     gait_phase,
            "gait_phase_name": gait_name,
            "gait_conf":      round(gait_conf, 3),
            "sample_count":   _sample_count,
            "delegate":       clf.delegate if clf else "—",
        })
        _history["t"].append(ts)
        _history["env"].append(envelope)
        _history["effort"].append(round(state.effort_level, 3))
        _history["servo"].append(int(state.servo_command))
        _history["gait"].append(gait_phase)


# ── HTML dashboard (self-contained, no CDN required) ────────────────────────
_DASHBOARD_HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0">
<title>Stark EXO — Live Dashboard</title>
<style>
  :root {
    --bg: #0a0e1a;
    --panel: #111827;
    --border: #1e293b;
    --accent: #3b82f6;
    --accent2: #10b981;
    --accent3: #f59e0b;
    --accent4: #ef4444;
    --text: #e2e8f0;
    --muted: #64748b;
    --red: #ef4444;
    --green: #10b981;
    --yellow: #f59e0b;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    background: var(--bg);
    color: var(--text);
    font-family: 'SF Mono', 'Fira Code', monospace;
    min-height: 100vh;
    display: flex;
    flex-direction: column;
  }

  /* ── Header ── */
  header {
    display: flex;
    align-items: center;
    justify-content: space-between;
    padding: 12px 20px;
    background: #070b14;
    border-bottom: 1px solid var(--border);
    flex-shrink: 0;
  }
  .brand {
    display: flex;
    align-items: center;
    gap: 12px;
  }
  .brand-logo {
    font-size: 22px;
    font-weight: 900;
    letter-spacing: -1px;
    color: var(--accent);
  }
  .brand-logo span { color: var(--accent2); }
  .brand-sub {
    font-size: 10px;
    color: var(--muted);
    letter-spacing: 2px;
    text-transform: uppercase;
  }
  .header-right {
    text-align: right;
    font-size: 11px;
    color: var(--muted);
    line-height: 1.7;
  }
  #clock { font-size: 14px; color: var(--text); font-weight: 600; }
  .dot {
    display: inline-block;
    width: 8px; height: 8px;
    border-radius: 50%;
    background: var(--accent4);
    margin-right: 5px;
    animation: pulse 1.5s infinite;
  }
  .dot.live { background: var(--green); }
  @keyframes pulse {
    0%,100% { opacity: 1; } 50% { opacity: 0.3; }
  }

  /* ── Grid ── */
  .grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    grid-template-rows: 1fr 1fr;
    gap: 12px;
    padding: 12px;
    flex: 1;
    min-height: 0;
  }
  @media (max-width: 700px) {
    .grid { grid-template-columns: 1fr; grid-template-rows: repeat(4, auto); }
  }

  /* ── Panel ── */
  .panel {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 14px;
    display: flex;
    flex-direction: column;
    gap: 8px;
    min-height: 0;
    overflow: hidden;
  }
  .panel-title {
    font-size: 10px;
    letter-spacing: 2px;
    text-transform: uppercase;
    color: var(--muted);
    display: flex;
    align-items: center;
    gap: 8px;
  }
  .panel-title .tag {
    background: var(--border);
    border-radius: 3px;
    padding: 1px 6px;
    font-size: 9px;
  }
  .big-val {
    font-size: 42px;
    font-weight: 900;
    line-height: 1;
    letter-spacing: -2px;
  }
  .big-unit { font-size: 14px; font-weight: 400; color: var(--muted); margin-left: 4px; }
  .sub-row {
    display: flex;
    gap: 16px;
    font-size: 11px;
    color: var(--muted);
  }
  .sub-row b { color: var(--text); }

  /* ── Canvas sparkline ── */
  canvas {
    width: 100%;
    flex: 1;
    min-height: 60px;
    border-radius: 4px;
  }

  /* ── Effort bar ── */
  .effort-bar-wrap {
    height: 12px;
    background: var(--border);
    border-radius: 6px;
    overflow: hidden;
  }
  .effort-bar {
    height: 100%;
    border-radius: 6px;
    transition: width 0.15s, background 0.3s;
    background: var(--green);
  }

  /* ── Zone pills ── */
  .zones {
    display: flex;
    gap: 6px;
    flex-wrap: wrap;
  }
  .zone-pill {
    padding: 3px 10px;
    border-radius: 20px;
    font-size: 10px;
    font-weight: 700;
    letter-spacing: 1px;
    text-transform: uppercase;
    border: 1px solid var(--border);
    color: var(--muted);
    transition: all 0.2s;
  }
  .zone-pill.active-minimal  { border-color: var(--accent2); color: var(--accent2); background: #10b98120; }
  .zone-pill.active-low      { border-color: var(--accent);  color: var(--accent);  background: #3b82f620; }
  .zone-pill.active-moderate { border-color: var(--yellow);  color: var(--yellow);  background: #f59e0b20; }
  .zone-pill.active-high     { border-color: var(--red);     color: var(--red);     background: #ef444420; }

  /* ── Gait phase ── */
  .gait-name {
    font-size: 20px;
    font-weight: 700;
    color: var(--accent3);
    line-height: 1.2;
  }
  .gait-phases {
    display: grid;
    grid-template-columns: repeat(4, 1fr);
    gap: 4px;
  }
  .gait-chip {
    font-size: 8px;
    padding: 3px 4px;
    border-radius: 3px;
    text-align: center;
    border: 1px solid var(--border);
    color: var(--muted);
    line-height: 1.3;
    transition: all 0.2s;
  }
  .gait-chip.active {
    border-color: var(--accent3);
    color: var(--accent3);
    background: #f59e0b18;
  }

  /* ── Servo gauge ── */
  .servo-arc-wrap {
    display: flex;
    justify-content: center;
    align-items: center;
    flex: 1;
    min-height: 0;
  }
  svg.servo-arc { width: min(160px, 100%); }

  /* ── Status footer ── */
  footer {
    display: flex;
    gap: 20px;
    padding: 8px 20px;
    background: #070b14;
    border-top: 1px solid var(--border);
    font-size: 10px;
    color: var(--muted);
    flex-shrink: 0;
    flex-wrap: wrap;
  }
  footer b { color: var(--text); }
  .estop-banner {
    display: none;
    position: fixed;
    top: 0; left: 0; right: 0;
    background: var(--red);
    color: white;
    text-align: center;
    padding: 8px;
    font-weight: 700;
    font-size: 14px;
    letter-spacing: 2px;
    z-index: 999;
  }
</style>
</head>
<body>

<div class="estop-banner" id="estop-banner">⚠ EMERGENCY STOP ACTIVE</div>

<header>
  <div class="brand">
    <div>
      <div class="brand-logo">STARK<span>EXO</span></div>
      <div class="brand-sub">Neural Exoskeleton Control System</div>
    </div>
  </div>
  <div class="header-right">
    <div id="clock">—</div>
    <div><span class="dot" id="ws-dot"></span><span id="ws-status">Connecting…</span></div>
    <div>Arduino UNO Q &nbsp;·&nbsp; QRB2210</div>
  </div>
</header>

<div class="grid">

  <!-- Panel 1: Raw EMG -->
  <div class="panel">
    <div class="panel-title">EMG Signal <span class="tag">RAW ENVELOPE</span></div>
    <div class="big-val" id="env-val">0<span class="big-unit">ADC</span></div>
    <div class="sub-row">
      <div>Peak <b id="env-peak-val">0</b></div>
      <div>Samples <b id="sample-count">0</b></div>
    </div>
    <canvas id="emg-canvas"></canvas>
  </div>

  <!-- Panel 2: Effort Level -->
  <div class="panel">
    <div class="panel-title">Effort Level <span class="tag">EXPONENTIAL ASSIST</span></div>
    <div class="big-val" id="effort-val" style="color:var(--accent2)">0.00</div>
    <div class="effort-bar-wrap"><div class="effort-bar" id="effort-bar" style="width:0%"></div></div>
    <div class="zones">
      <div class="zone-pill" id="zone-minimal">Minimal</div>
      <div class="zone-pill" id="zone-low">Low</div>
      <div class="zone-pill" id="zone-moderate">Moderate</div>
      <div class="zone-pill" id="zone-high">High</div>
    </div>
    <canvas id="effort-canvas"></canvas>
  </div>

  <!-- Panel 3: Gait Phase -->
  <div class="panel">
    <div class="panel-title">Gait Phase <span class="tag" id="gait-delegate">TFLite</span></div>
    <div class="gait-name" id="gait-name">—</div>
    <div class="sub-row">
      <div>Confidence <b id="gait-conf">—</b></div>
      <div>Phase <b id="gait-idx">—</b>/8</div>
    </div>
    <div class="gait-phases" id="gait-phases"></div>
    <canvas id="gait-canvas"></canvas>
  </div>

  <!-- Panel 4: Servo Output -->
  <div class="panel">
    <div class="panel-title">Servo Output <span class="tag">ASSIST %</span></div>
    <div class="big-val" id="servo-val" style="color:var(--accent3)">0<span class="big-unit">%</span></div>
    <div class="sub-row">
      <div>Assist <b id="assist-val">0</b>%</div>
      <div>Fatigue <b id="fatigue-val">FRESH</b></div>
      <div>Delegate <b id="delegate-val">—</b></div>
    </div>
    <div class="servo-arc-wrap">
      <svg class="servo-arc" viewBox="0 0 160 100">
        <path d="M 20 90 A 60 60 0 0 1 140 90" fill="none" stroke="#1e293b" stroke-width="12" stroke-linecap="round"/>
        <path id="servo-arc-path" d="M 20 90 A 60 60 0 0 1 140 90" fill="none" stroke="#f59e0b" stroke-width="12" stroke-linecap="round"
              stroke-dasharray="0 188" style="transition: stroke-dasharray 0.2s"/>
        <text x="80" y="78" text-anchor="middle" fill="#e2e8f0" font-size="22" font-weight="900" id="servo-arc-text">0%</text>
        <text x="14" y="100" fill="#64748b" font-size="9">0</text>
        <text x="134" y="100" fill="#64748b" font-size="9">100</text>
      </svg>
    </div>
  </div>

</div>

<footer>
  <div><span class="dot live" style="animation:none;background:var(--accent)"></span>Arduino UNO Q</div>
  <div>IP <b>""" + "192.168.31.59" + r"""</b></div>
  <div>EMG <b>EXG Pill @ 3.3V</b></div>
  <div>Model <b>CNN-LSTM FP16</b></div>
  <div>Latency <b>~51ms</b></div>
  <div id="footer-ts" style="margin-left:auto">—</div>
</footer>

<script>
// ── Gait phase chips ─────────────────────────────────────────────────────────
const PHASE_NAMES = [
  "Initial\nContact","Loading\nResp","Mid\nStance","Terminal\nStance",
  "Pre\nSwing","Initial\nSwing","Mid\nSwing","Terminal\nSwing"
];
const gpWrap = document.getElementById('gait-phases');
PHASE_NAMES.forEach((n,i) => {
  const d = document.createElement('div');
  d.className = 'gait-chip';
  d.id = 'gp-' + i;
  d.textContent = n;
  gpWrap.appendChild(d);
});

// ── Clock ─────────────────────────────────────────────────────────────────────
function updateClock() {
  const now = new Date();
  document.getElementById('clock').textContent =
    now.toLocaleDateString('en-IN', {weekday:'short', day:'2-digit', month:'short', year:'numeric'}) +
    '  ' + now.toLocaleTimeString('en-IN', {hour:'2-digit', minute:'2-digit', second:'2-digit'});
}
updateClock();
setInterval(updateClock, 1000);

// ── Canvas sparklines ─────────────────────────────────────────────────────────
class Sparkline {
  constructor(id, color, yMin, yMax) {
    this.canvas = document.getElementById(id);
    this.ctx = this.canvas.getContext('2d');
    this.color = color;
    this.yMin = yMin;
    this.yMax = yMax;
    this.data = [];
    this.maxPoints = 200;
  }
  push(v) {
    this.data.push(v);
    if (this.data.length > this.maxPoints) this.data.shift();
    this.draw();
  }
  draw() {
    const c = this.canvas, ctx = this.ctx;
    const W = c.clientWidth * devicePixelRatio;
    const H = c.clientHeight * devicePixelRatio;
    if (c.width !== W || c.height !== H) { c.width = W; c.height = H; }
    ctx.clearRect(0, 0, W, H);
    if (this.data.length < 2) return;
    const n = this.data.length;
    const range = this.yMax - this.yMin || 1;
    ctx.beginPath();
    ctx.strokeStyle = this.color;
    ctx.lineWidth = 1.5 * devicePixelRatio;
    ctx.lineJoin = 'round';
    this.data.forEach((v, i) => {
      const x = (i / (n - 1)) * W;
      const y = H - ((v - this.yMin) / range) * H * 0.9 - H * 0.05;
      i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
    });
    ctx.stroke();
    // Fill
    ctx.lineTo(W, H); ctx.lineTo(0, H); ctx.closePath();
    ctx.fillStyle = this.color + '18';
    ctx.fill();
  }
}

const emgSpark    = new Sparkline('emg-canvas',    '#ef4444', 0, 500);
const effortSpark = new Sparkline('effort-canvas', '#3b82f6', 0, 1);
const gaitSpark   = new Sparkline('gait-canvas',   '#f59e0b', 0, 7);

// ── Servo arc ────────────────────────────────────────────────────────────────
const ARC_LEN = 188;
function setServoArc(pct) {
  const filled = (pct / 100) * ARC_LEN;
  document.getElementById('servo-arc-path').setAttribute('stroke-dasharray', `${filled} ${ARC_LEN}`);
  document.getElementById('servo-arc-text').textContent = pct + '%';
  const hue = pct < 40 ? '#10b981' : pct < 70 ? '#f59e0b' : '#ef4444';
  document.getElementById('servo-arc-path').setAttribute('stroke', hue);
}

// ── Effort bar + zone pills ──────────────────────────────────────────────────
const EFFORT_COLORS = { minimal:'#10b981', low:'#3b82f6', moderate:'#f59e0b', high:'#ef4444' };
function setEffort(val, zone) {
  const bar = document.getElementById('effort-bar');
  bar.style.width = (val * 100) + '%';
  bar.style.background = EFFORT_COLORS[zone] || '#3b82f6';
  document.getElementById('effort-val').style.color = EFFORT_COLORS[zone] || '#3b82f6';
  ['minimal','low','moderate','high'].forEach(z => {
    const el = document.getElementById('zone-' + z);
    el.className = 'zone-pill' + (z === zone ? ' active-' + z : '');
  });
}

// ── WebSocket ────────────────────────────────────────────────────────────────
let ws, reconnTimer;
const dot = document.getElementById('ws-dot');
const wsStatus = document.getElementById('ws-status');

function connect() {
  const url = `ws://${location.hostname}:8888/ws`;
  ws = new WebSocket(url);
  ws.onopen = () => {
    dot.className = 'dot live';
    wsStatus.textContent = 'Live';
    clearTimeout(reconnTimer);
  };
  ws.onclose = ws.onerror = () => {
    dot.className = 'dot';
    wsStatus.textContent = 'Reconnecting…';
    reconnTimer = setTimeout(connect, 2000);
  };
  ws.onmessage = (ev) => {
    const d = JSON.parse(ev.data);

    // History mode (initial burst)
    if (d.history) {
      d.history.env.forEach(v => emgSpark.push(v));
      d.history.effort.forEach(v => effortSpark.push(v));
      d.history.gait.forEach(v => gaitSpark.push(v));
      return;
    }

    // Live update
    document.getElementById('env-val').innerHTML = `${d.env}<span class="big-unit">ADC</span>`;
    document.getElementById('env-peak-val').textContent = d.env_peak || d.env;
    document.getElementById('sample-count').textContent = d.sample_count.toLocaleString();

    document.getElementById('effort-val').textContent = d.effort.toFixed(2);
    setEffort(d.effort, d.zone);

    document.getElementById('gait-name').textContent = d.gait_phase_name || '—';
    document.getElementById('gait-conf').textContent = d.gait_conf ? (d.gait_conf * 100).toFixed(0) + '%' : '—';
    document.getElementById('gait-idx').textContent = d.gait_phase !== undefined ? d.gait_phase + 1 : '—';
    document.getElementById('gait-delegate').textContent = d.delegate || 'TFLite';
    PHASE_NAMES.forEach((_, i) => {
      document.getElementById('gp-' + i).className = 'gait-chip' + (i === d.gait_phase ? ' active' : '');
    });

    document.getElementById('servo-val').innerHTML = `${d.servo}<span class="big-unit">%</span>`;
    document.getElementById('assist-val').textContent = d.assist;
    document.getElementById('fatigue-val').textContent = d.fatigue;
    document.getElementById('delegate-val').textContent = d.delegate;
    setServoArc(d.servo);

    // Estop banner
    document.getElementById('estop-banner').style.display = d.estop ? 'block' : 'none';

    // Footer timestamp
    document.getElementById('footer-ts').textContent =
      'Updated ' + new Date().toLocaleTimeString('en-IN');

    // Sparklines
    emgSpark.push(d.env);
    effortSpark.push(d.effort);
    gaitSpark.push(d.gait_phase);
  };
}

window.addEventListener('load', connect);
window.addEventListener('resize', () => {
  emgSpark.draw(); effortSpark.draw(); gaitSpark.draw();
});
</script>
</body>
</html>"""


# ── WebSocket + HTTP server ──────────────────────────────────────────────────
async def ws_handler(websocket):
    """Handle one browser connection."""
    with _clients_lock:
        _clients.add(websocket)

    # Send history burst so the page isn't blank on load
    with _state_lock:
        hist = {k: list(v) for k, v in _history.items()}
    await websocket.send(json.dumps({"history": hist}))

    try:
        await websocket.wait_closed()
    finally:
        pass  # WeakSet auto-removes


async def http_handler(reader, writer):
    """Minimal HTTP server: GET / → HTML, GET /ws → upgrade (handled by ws server)."""
    req = await reader.read(1024)
    line = req.decode(errors="replace").split("\r\n")[0]
    if line.startswith("GET /ws"):
        # WebSocket upgrade handled by the ws server on the same port — shouldn't reach here
        writer.close()
        return
    # Serve dashboard HTML
    body = _DASHBOARD_HTML.encode()
    writer.write(
        b"HTTP/1.1 200 OK\r\n"
        b"Content-Type: text/html; charset=utf-8\r\n"
        b"Connection: close\r\n"
        b"Cache-Control: no-store\r\n"
        + f"Content-Length: {len(body)}\r\n\r\n".encode()
        + body
    )
    await writer.drain()
    writer.close()


async def broadcast_loop():
    """Push state to all browsers at ~10 Hz."""
    while True:
        await asyncio.sleep(0.1)
        with _state_lock:
            msg = json.dumps(_state)
        dead = []
        for ws in list(_clients):
            try:
                await ws.send(msg)
            except Exception:
                dead.append(ws)


HTTP_PORT = 8887  # plain HTTP — serves the dashboard HTML page
# WS_PORT 8888   — WebSocket live data feed

async def http_serve(reader, writer):
    """Minimal HTTP/1.0 handler — serves the dashboard HTML for any GET request."""
    try:
        await reader.read(4096)  # consume request headers
        body = _DASHBOARD_HTML.encode()
        writer.write(
            b"HTTP/1.0 200 OK\r\n"
            b"Content-Type: text/html; charset=utf-8\r\n"
            + f"Content-Length: {len(body)}\r\n".encode()
            + b"Cache-Control: no-store\r\nConnection: close\r\n\r\n"
            + body
        )
        await writer.drain()
    except Exception:
        pass
    finally:
        writer.close()


async def serve():
    """HTTP on 8887 (page), WebSocket on 8888 (live data)."""
    board_ip = os.environ.get("BOARD_IP", "192.168.31.59")

    # Plain HTTP for the dashboard page
    http_server = await asyncio.start_server(http_serve, "0.0.0.0", HTTP_PORT)

    # WebSocket for live data
    ws_server = await websockets.serve(ws_handler, "0.0.0.0", WS_PORT)

    print(f"[dashboard] ✓ Open in browser:    http://{board_ip}:{HTTP_PORT}/")
    print(f"[dashboard] ✓ WebSocket live feed: ws://{board_ip}:{WS_PORT}/ws")
    asyncio.create_task(broadcast_loop())
    async with http_server, ws_server:
        await asyncio.gather(http_server.serve_forever(), ws_server.wait_closed())


def _run_async():
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    loop.run_until_complete(serve())


# ── Main ─────────────────────────────────────────────────────────────────────
def main():
    Bridge.provide("emg_sample", on_emg_sample)
    print("[dashboard] Bridge handler registered. Starting servers…")

    # Run asyncio in a background thread — Bridge/App.run() owns the main thread
    t = threading.Thread(target=_run_async, daemon=True)
    t.start()

    try:
        App.run()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
