#!/usr/bin/env python3
"""Self-contained Web UI & REST server for live interactive 100 Hz STM32 CAN HIL control on can0."""

from __future__ import annotations

import argparse
import json
import pathlib
import sys
import urllib.parse
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from interactive_hil import (
    CMD_MODE_RUN_PID,
    CMD_MODE_STOP,
    ECU_STATE_NAMES,
    LiveHilBench,
)

DASHBOARD_HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>STM32 + RPi 5 CAN HIL Control Desk</title>
<style>
  :root {
    --bg: #0d1117;
    --panel: #161b22;
    --panel-alt: #1c222b;
    --border: #30363d;
    --text: #e6edf3;
    --muted: #8b949e;
    --blue: #58a6ff;
    --green: #3fb950;
    --red: #f85149;
    --amber: #d29922;
    --purple: #bc8cff;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Inter, sans-serif;
    background: var(--bg);
    color: var(--text);
    padding: 14px;
    line-height: 1.4;
  }
  header {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 12px 18px;
    margin-bottom: 12px;
  }
  .title-block h1 { font-size: 18px; font-weight: 700; letter-spacing: 0.2px; }
  .title-block p { font-size: 12px; color: var(--muted); margin-top: 2px; }
  .badges { display: flex; align-items: center; gap: 10px; flex-wrap: wrap; }
  .pill {
    padding: 6px 12px;
    border-radius: 999px;
    font-size: 12px;
    font-weight: 700;
    border: 1px solid var(--border);
    background: var(--panel-alt);
  }
  .pill.stop { color: #c9d1d9; border-color: #6e7681; }
  .pill.active { color: #3fb950; border-color: #3fb950; background: rgba(63,185,80,0.12); }
  .pill.fault {
    color: #fff;
    background: #da3633;
    border-color: #f85149;
    animation: pulse 1s infinite;
  }
  @keyframes pulse {
    0%, 100% { box-shadow: 0 0 0 0 rgba(248,81,73,0.65); }
    50% { box-shadow: 0 0 0 8px rgba(248,81,73,0); }
  }
  .kpi-row {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(150px, 1fr));
    gap: 10px;
    margin-bottom: 12px;
  }
  .kpi {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 10px 14px;
  }
  .kpi .lbl { font-size: 11px; color: var(--muted); text-transform: uppercase; letter-spacing: 0.5px; }
  .kpi .val { font-size: 22px; font-weight: 700; margin-top: 3px; font-variant-numeric: tabular-nums; }
  .kpi .sub { font-size: 11px; color: var(--muted); margin-top: 2px; }
  .main-grid {
    display: grid;
    grid-template-columns: 370px 1fr;
    gap: 12px;
    align-items: start;
  }
  @media (max-width: 980px) {
    .main-grid { grid-template-columns: 1fr; }
  }
  .card {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 14px;
    margin-bottom: 12px;
  }
  .card h2 {
    font-size: 13px;
    text-transform: uppercase;
    letter-spacing: 0.6px;
    color: var(--muted);
    margin-bottom: 10px;
    border-bottom: 1px solid var(--border);
    padding-bottom: 6px;
  }
  .card.fault-card { border-color: rgba(248,81,73,0.5); }
  .card.fault-card h2 { color: #ff7b72; }
  .btn-row { display: flex; gap: 8px; flex-wrap: wrap; margin-bottom: 10px; }
  button {
    flex: 1;
    min-width: 90px;
    padding: 9px 10px;
    border-radius: 7px;
    border: 1px solid var(--border);
    background: var(--panel-alt);
    color: var(--text);
    font-size: 13px;
    font-weight: 600;
    cursor: pointer;
    transition: all 0.12s ease;
  }
  button:hover { filter: brightness(1.18); }
  button:active { transform: translateY(1px); }
  button.primary { background: #238636; border-color: #2ea043; color: #fff; }
  button.danger { background: #b62324; border-color: #f85149; color: #fff; }
  button.warn { background: #9e6a03; border-color: #d29922; color: #fff; }
  button.active-toggle { background: #da3633; border-color: #ff7b72; color: #fff; }
  button.chip { flex: 0 1 auto; min-width: 0; padding: 6px 10px; font-size: 12px; }
  .ctrl-group { margin-bottom: 12px; }
  .ctrl-head {
    display: flex;
    justify-content: space-between;
    font-size: 12.5px;
    margin-bottom: 4px;
  }
  .ctrl-head strong { color: var(--blue); font-variant-numeric: tabular-nums; }
  input[type="range"] {
    width: 100%;
    accent-color: var(--blue);
    cursor: pointer;
  }
  .fault-card input[type="range"] { accent-color: var(--red); }
  .scope-stack { display: flex; flex-direction: column; gap: 10px; }
  .scope-box {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 10px 12px;
  }
  .scope-hdr {
    display: flex;
    justify-content: space-between;
    align-items: center;
    font-size: 12px;
    margin-bottom: 6px;
    color: var(--muted);
  }
  .legend { display: flex; gap: 12px; font-size: 11.5px; }
  .dot { display: inline-block; width: 9px; height: 9px; border-radius: 50%; margin-right: 4px; vertical-align: middle; }
  canvas { width: 100%; height: 185px; display: block; background: #0b0f14; border-radius: 6px; }
  .hint { font-size: 11.5px; color: var(--muted); margin-top: 6px; }
</style>
</head>
<body>

<header>
  <div class="title-block">
    <h1>STM32 + Raspberry Pi 5 · Real-Time CAN HIL Control Desk</h1>
    <p>500 kbps SocketCAN (can0) · 100 Hz Phase-Locked 2nd-Order DC Motor Plant (20-Substep RK4)</p>
  </div>
  <div class="badges">
    <span id="connPill" class="pill">Connecting...</span>
    <span id="ecuPill" class="pill stop">ECU: STOP</span>
  </div>
</header>

<section class="kpi-row">
  <div class="kpi">
    <div class="lbl">Motor Speed</div>
    <div class="val" id="kSpeed" style="color:#ff7b72">0.0 RPM</div>
    <div class="sub" id="kTarget">Target: 0.0 RPM</div>
  </div>
  <div class="kpi">
    <div class="lbl">STM32 Voltage</div>
    <div class="val" id="kVolt" style="color:#3fb950">0.00 V</div>
    <div class="sub">Rail: ±24.0 V</div>
  </div>
  <div class="kpi">
    <div class="lbl">Armature Current</div>
    <div class="val" id="kCurr" style="color:#f0883e">0.00 A</div>
    <div class="sub" id="kLoad">Load: 0.00 Nm</div>
  </div>
  <div class="kpi">
    <div class="lbl">Winding Temp / R(T)</div>
    <div class="val" id="kTemp" style="color:#bc8cff">25.0 °C</div>
    <div class="sub" id="kRes">R_eff: 2.00 Ω</div>
  </div>
  <div class="kpi">
    <div class="lbl">CAN Bus Telemetry</div>
    <div class="val" id="kRx" style="color:#58a6ff">0</div>
    <div class="sub" id="kDrop">0x100 RX · 0x200 Drop: 0</div>
  </div>
</section>

<main class="main-grid">
  <div class="controls-col">
    <div class="card">
      <h2>Master Actuator Control</h2>
      <div class="btn-row">
        <button class="primary" onclick="sendCtrl({cmd_mode: 1})">▶ RUN PID</button>
        <button class="danger" onclick="sendCtrl({cmd_mode: 0, target_rpm: 0})">■ STOP / CLEAR</button>
        <button onclick="sendCtrl({action: 'reset'})">↺ RESET</button>
      </div>
      <div class="btn-row">
        <button class="chip" onclick="setPresetSpeed(1000)">+1000 RPM</button>
        <button class="chip" onclick="setPresetSpeed(500)">+500 RPM</button>
        <button class="chip" onclick="setPresetSpeed(0)">0 RPM</button>
        <button class="chip" onclick="setPresetSpeed(-500)">-500 RPM</button>
        <button class="chip" onclick="setPresetSpeed(-1000)">-1000 RPM</button>
      </div>

      <div class="ctrl-group">
        <div class="ctrl-head"><span>Target Speed</span><strong id="vSp">0 RPM</strong></div>
        <input id="slSp" type="range" min="-1500" max="1500" step="50" value="0"
               oninput="updateLabel('vSp', this.value + ' RPM'); sendCtrl({target_rpm: Number(this.value)})" />
      </div>

      <div class="ctrl-group">
        <div class="ctrl-head"><span>Setpoint Ramp Slew (0 = Hard Step)</span><strong id="vRamp">0 RPM/s</strong></div>
        <input id="slRamp" type="range" min="0" max="5000" step="250" value="0"
               oninput="updateLabel('vRamp', this.value == 0 ? 'Hard Step (0)' : this.value + ' RPM/s'); sendCtrl({ramp_rpm_s: Number(this.value)})" />
      </div>

      <div class="ctrl-group">
        <div class="ctrl-head"><span>External Shaft Load Torque</span><strong id="vLoad">0.00 Nm</strong></div>
        <input id="slLoad" type="range" min="-0.30" max="0.30" step="0.02" value="0"
               oninput="updateLabel('vLoad', Number(this.value).toFixed(2) + ' Nm'); sendCtrl({load_torque_nm: Number(this.value)})" />
        <div class="btn-row" style="margin-top:6px; margin-bottom:0;">
          <button class="chip" onclick="setLoad(0.00)">0.00 Nm</button>
          <button class="chip" onclick="setLoad(0.20)">⚡ +0.20 Nm</button>
          <button class="chip" onclick="setLoad(-0.20)">⚡ -0.20 Nm</button>
        </div>
      </div>
    </div>

    <div class="card fault-card">
      <h2>Fault Injection & ISO 26262 Safety</h2>
      <div class="btn-row">
        <button id="btnMute" class="warn" onclick="toggleMute()">✂ SENSOR BLACKOUT: OFF</button>
      </div>
      <p class="hint" style="margin-top:-4px; margin-bottom:10px;">
        Mutes 0x200 feedback -> STM32 trips <b>FAULT_LATCHED</b> in 100 ms. Unmute to prove zero auto-restart, then click <b>STOP / CLEAR</b>.
      </p>

      <div class="ctrl-group">
        <div class="ctrl-head"><span>CAN Feedback Delay (0x200)</span><strong id="vDelay" style="color:#ff7b72">0 ms</strong></div>
        <input id="slDelay" type="range" min="0" max="100" step="5" value="0"
               oninput="updateLabel('vDelay', this.value + ' ms'); sendCtrl({fb_delay_ms: Number(this.value)})" />
        <div class="btn-row" style="margin-top:6px; margin-bottom:0;">
          <button class="chip" onclick="setDelay(0)">0 ms</button>
          <button class="chip" onclick="setDelay(25)">25 ms</button>
          <button class="chip" onclick="setDelay(40)">40 ms (Oscillate)</button>
          <button class="chip" onclick="setDelay(80)">80 ms</button>
        </div>
      </div>

      <div class="ctrl-group" style="margin-bottom:0;">
        <div class="ctrl-head"><span>Random CAN Packet Loss</span><strong id="vDrop" style="color:#ff7b72">0 %</strong></div>
        <input id="slDrop" type="range" min="0" max="90" step="5" value="0"
               oninput="updateLabel('vDrop', this.value + ' %'); sendCtrl({fb_drop_rate: Number(this.value) / 100.0})" />
      </div>
    </div>

    <div class="card">
      <h2>Physical Motor Realism</h2>
      <div class="btn-row">
        <button id="btnRealism" onclick="toggleRealism()">Realism (Friction + Thermal + Noise): OFF</button>
      </div>
      <div class="ctrl-group">
        <div class="ctrl-head"><span>Winding Temperature Soak</span><strong id="vTemp">25 °C</strong></div>
        <input id="slTemp" type="range" min="25" max="120" step="5" value="25"
               oninput="updateLabel('vTemp', this.value + ' °C'); sendCtrl({realism_enabled: true, pending_temp_c: Number(this.value)})" />
      </div>
      <div class="ctrl-group" style="margin-bottom:0;">
        <div class="ctrl-head"><span>Rotor Inertia J (Default 0.001)</span><strong id="vJ">0.0010 kg·m²</strong></div>
        <input id="slJ" type="range" min="0.0005" max="0.0040" step="0.0005" value="0.0010"
               oninput="updateLabel('vJ', Number(this.value).toFixed(4) + ' kg·m²'); sendCtrl({inertia_kg_m2: Number(this.value)})" />
      </div>
    </div>
  </div>

  <div class="scope-stack">
    <div class="scope-box">
      <div class="scope-hdr">
        <span><b>1. Rotor Speed Tracking [RPM]</b> (Last 15 s)</span>
        <div class="legend">
          <span><i class="dot" style="background:#58a6ff"></i>Target</span>
          <span><i class="dot" style="background:#ff7b72"></i>Measured Speed</span>
        </div>
      </div>
      <canvas id="cvSpeed"></canvas>
    </div>

    <div class="scope-box">
      <div class="scope-hdr">
        <span><b>2. STM32 Control Voltage [V]</b> (±24 V Supply Rail)</span>
        <div class="legend">
          <span><i class="dot" style="background:#3fb950"></i>Voltage [V]</span>
        </div>
      </div>
      <canvas id="cvVolt"></canvas>
    </div>

    <div class="scope-box">
      <div class="scope-hdr">
        <span><b>3. Armature Current [A] & External Load [Nm]</b></span>
        <div class="legend">
          <span><i class="dot" style="background:#f0883e"></i>Current [A]</span>
          <span><i class="dot" style="background:#bc8cff"></i>Load [Nm × 20]</span>
        </div>
      </div>
      <canvas id="cvCurr"></canvas>
    </div>
  </div>
</main>

<script>
let uiState = { mute_tx: false, realism_enabled: false };
let userDragging = false;

function updateLabel(id, txt) {
  document.getElementById(id).textContent = txt;
}

async function sendCtrl(payload) {
  try {
    const res = await fetch('/api/control', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(payload),
    });
    if (res.ok) {
      const data = await res.json();
      syncControlsFromServer(data.controls, true);
    }
  } catch (e) {
    console.error(e);
  }
}

function setPresetSpeed(rpm) {
  document.getElementById('slSp').value = rpm;
  updateLabel('vSp', rpm + ' RPM');
  sendCtrl({ target_rpm: rpm, cmd_mode: 1 });
}

function setLoad(nm) {
  document.getElementById('slLoad').value = nm;
  updateLabel('vLoad', nm.toFixed(2) + ' Nm');
  sendCtrl({ load_torque_nm: nm });
}

function setDelay(ms) {
  document.getElementById('slDelay').value = ms;
  updateLabel('vDelay', ms + ' ms');
  sendCtrl({ fb_delay_ms: ms });
}

function toggleMute() {
  sendCtrl({ mute_tx: !uiState.mute_tx });
}

function toggleRealism() {
  sendCtrl({ realism_enabled: !uiState.realism_enabled });
}

function syncControlsFromServer(c, force) {
  uiState.mute_tx = !!c.mute_tx;
  uiState.realism_enabled = !!c.realism_enabled;

  const btnMute = document.getElementById('btnMute');
  btnMute.textContent = uiState.mute_tx ? '✂ SENSOR BLACKOUT: ACTIVE (MUTED!)' : '✂ SENSOR BLACKOUT: OFF';
  btnMute.className = uiState.mute_tx ? 'active-toggle' : 'warn';

  const btnR = document.getElementById('btnRealism');
  btnR.textContent = uiState.realism_enabled
    ? 'Realism (Friction + Thermal + Noise): ON'
    : 'Realism (Friction + Thermal + Noise): OFF';
  btnR.className = uiState.realism_enabled ? 'primary' : '';

  if (force || !userDragging) {
    document.getElementById('slSp').value = c.target_rpm;
    updateLabel('vSp', Math.round(c.target_rpm) + ' RPM');
    document.getElementById('slRamp').value = c.ramp_rpm_s;
    updateLabel('vRamp', c.ramp_rpm_s == 0 ? 'Hard Step (0)' : Math.round(c.ramp_rpm_s) + ' RPM/s');
    document.getElementById('slLoad').value = c.load_torque_nm;
    updateLabel('vLoad', Number(c.load_torque_nm).toFixed(2) + ' Nm');
    document.getElementById('slDelay').value = c.fb_delay_ms;
    updateLabel('vDelay', Math.round(c.fb_delay_ms) + ' ms');
    document.getElementById('slDrop').value = Math.round(c.fb_drop_rate * 100);
    updateLabel('vDrop', Math.round(c.fb_drop_rate * 100) + ' %');
    document.getElementById('slJ').value = c.inertia_kg_m2;
    updateLabel('vJ', Number(c.inertia_kg_m2).toFixed(4) + ' kg·m²');
  }
}

document.querySelectorAll('input[type="range"]').forEach(el => {
  el.addEventListener('pointerdown', () => { userDragging = true; });
  el.addEventListener('pointerup', () => { userDragging = false; });
});

function drawScope(canvasId, tArr, seriesList, yMin, yMax, guideLines = []) {
  const cv = document.getElementById(canvasId);
  const dpr = window.devicePixelRatio || 1;
  const w = cv.clientWidth;
  const h = cv.clientHeight;
  if (cv.width !== Math.floor(w * dpr) || cv.height !== Math.floor(h * dpr)) {
    cv.width = Math.floor(w * dpr);
    cv.height = Math.floor(h * dpr);
  }
  const ctx = cv.getContext('2d');
  ctx.save();
  ctx.scale(dpr, dpr);
  ctx.clearRect(0, 0, w, h);

  const padL = 46, padR = 12, padT = 10, padB = 20;
  const pw = w - padL - padR;
  const ph = h - padT - padB;

  const mapY = (v) => padT + ph * (1 - (v - yMin) / (yMax - yMin));

  // Horizontal grid + y labels
  ctx.strokeStyle = '#1f2937';
  ctx.fillStyle = '#8b949e';
  ctx.font = '10.5px monospace';
  ctx.lineWidth = 1;
  const ticks = 4;
  for (let i = 0; i <= ticks; i++) {
    const val = yMin + (i / ticks) * (yMax - yMin);
    const y = mapY(val);
    ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(w - padR, y); ctx.stroke();
    ctx.fillText(val.toFixed(yMax <= 30 && yMax >= -30 ? 0 : 0), 4, y + 3.5);
  }

  // Zero / rail guide lines
  for (const g of guideLines) {
    if (g.v < yMin || g.v > yMax) continue;
    const y = mapY(g.v);
    ctx.save();
    ctx.strokeStyle = g.color;
    ctx.setLineDash([4, 4]);
    ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(w - padR, y); ctx.stroke();
    ctx.restore();
  }

  if (!tArr || tArr.length < 2) { ctx.restore(); return; }
  const tMax = tArr[tArr.length - 1];
  const tMin = tMax - 15.0;
  const mapX = (t) => padL + pw * ((t - tMin) / 15.0);

  // Time labels
  ctx.fillStyle = '#8b949e';
  for (let s = 0; s <= 15; s += 3) {
    const x = padL + pw * (s / 15.0);
    ctx.fillText('-' + (15 - s) + 's', x - 10, h - 5);
  }

  // Plot series
  for (const ser of seriesList) {
    ctx.save();
    ctx.strokeStyle = ser.color;
    ctx.lineWidth = ser.width || 2;
    if (ser.dash) ctx.setLineDash(ser.dash);
    ctx.beginPath();
    let started = false;
    for (let i = 0; i < tArr.length; i++) {
      const x = mapX(tArr[i]);
      if (x < padL) continue;
      const clamped = Math.max(yMin, Math.min(yMax, ser.data[i]));
      const y = mapY(clamped);
      if (!started) { ctx.moveTo(x, y); started = true; }
      else { ctx.lineTo(x, y); }
    }
    ctx.stroke();
    ctx.restore();
  }
  ctx.restore();
}

async function poll() {
  try {
    const res = await fetch('/api/telemetry?window=15');
    if (!res.ok) throw new Error('HTTP ' + res.status);
    const d = await res.json();
    const l = d.latest;
    const c = d.controls;

    const conn = document.getElementById('connPill');
    conn.textContent = 'ONLINE · can0 @ 100 Hz';
    conn.className = 'pill active';

    const ecuPill = document.getElementById('ecuPill');
    ecuPill.textContent = 'ECU: ' + l.ecu_state_name;
    ecuPill.className = 'pill ' + (l.ecu_status === 1 ? 'active' : (l.ecu_status === 2 ? 'fault' : 'stop'));

    document.getElementById('kSpeed').textContent = l.true_speed_rpm.toFixed(1) + ' RPM';
    document.getElementById('kTarget').textContent = 'Target: ' + l.ramped_rpm.toFixed(1) + ' RPM (Err ' + (l.ramped_rpm - l.true_speed_rpm).toFixed(1) + ')';
    document.getElementById('kVolt').textContent = l.voltage_v.toFixed(2) + ' V';
    document.getElementById('kCurr').textContent = l.current_a.toFixed(2) + ' A';
    document.getElementById('kCurr').style.color = Math.abs(l.current_a) > 8.0 ? '#f85149' : '#f0883e';
    document.getElementById('kLoad').textContent = 'Load: ' + l.load_nm.toFixed(2) + ' Nm';
    document.getElementById('kTemp').textContent = l.temp_c.toFixed(1) + ' °C';
    document.getElementById('kRes').textContent = 'R_eff: ' + l.r_eff_ohm.toFixed(2) + ' Ω';
    document.getElementById('kRx').textContent = l.rx_total;
    document.getElementById('kDrop').textContent = '0x100 RX · 0x200 Drop: ' + l.tx_dropped;

    syncControlsFromServer(c, false);

    const h = d.history;
    drawScope('cvSpeed', h.t, [
      { data: h.sp, color: '#58a6ff', width: 1.8, dash: [5, 4] },
      { data: h.spd, color: '#ff7b72', width: 2.2 },
    ], -1600, 1600, [{ v: 0, color: '#444c56' }]);

    drawScope('cvVolt', h.t, [
      { data: h.v, color: '#3fb950', width: 2.0 },
    ], -26, 26, [
      { v: 0, color: '#444c56' },
      { v: 24, color: '#8b2c2c' },
      { v: -24, color: '#8b2c2c' },
    ]);

    const loadScaled = h.load.map(v => v * 20.0);
    const maxAbsI = Math.max(6, ...h.i.map(Math.abs), ...loadScaled.map(Math.abs));
    const iLim = Math.ceil(maxAbsI / 2) * 2;
    drawScope('cvCurr', h.t, [
      { data: loadScaled, color: '#bc8cff', width: 1.6, dash: [5, 3] },
      { data: h.i, color: '#f0883e', width: 2.0 },
    ], -iLim, iLim, [{ v: 0, color: '#444c56' }]);
  } catch (e) {
    const conn = document.getElementById('connPill');
    conn.textContent = 'DISCONNECTED';
    conn.className = 'pill fault';
  }
}

setInterval(poll, 100);
poll();
</script>
</body>
</html>
"""


def make_handler(bench: LiveHilBench) -> type[BaseHTTPRequestHandler]:
    class HilRequestHandler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: object) -> None:
            # Keep console quiet during 10 Hz dashboard polling
            return

        def _send_json(self, obj: dict[str, object], status: int = HTTPStatus.OK) -> None:
            raw = json.dumps(obj).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self) -> None:
            parsed = urllib.parse.urlparse(self.path)
            if parsed.path in ("/", "/index.html"):
                body = DASHBOARD_HTML.encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if parsed.path == "/api/telemetry":
                qs = urllib.parse.parse_qs(parsed.query)
                win = float(qs.get("window", ["15"])[0])
                win = max(2.0, min(60.0, win))
                latest = bench.latest()
                ctrl = bench.get_controls()
                hist = bench.snapshot_history(win)
                # Downsample 100 Hz -> 50 Hz for lightweight browser canvas drawing
                hist_ds = hist[::2] if len(hist) > 400 else hist
                if latest is None:
                    self._send_json({"error": "No telemetry yet"}, status=HTTPStatus.SERVICE_UNAVAILABLE)
                    return

                self._send_json(
                    {
                        "latest": {
                            "t_s": latest.t_s,
                            "target_rpm": latest.target_rpm,
                            "ramped_rpm": latest.ramped_rpm,
                            "true_speed_rpm": latest.true_speed_rpm,
                            "meas_speed_rpm": latest.meas_speed_rpm,
                            "voltage_v": latest.voltage_v,
                            "current_a": latest.current_a,
                            "load_nm": latest.load_nm,
                            "temp_c": latest.temp_c,
                            "r_eff_ohm": latest.r_eff_ohm,
                            "ecu_status": latest.ecu_status,
                            "ecu_state_name": ECU_STATE_NAMES.get(latest.ecu_status, str(latest.ecu_status)),
                            "rx_total": latest.rx_total,
                            "tx_dropped": latest.tx_dropped,
                        },
                        "controls": {
                            "target_rpm": ctrl.target_rpm,
                            "cmd_mode": ctrl.cmd_mode,
                            "ramp_rpm_s": ctrl.ramp_rpm_s,
                            "load_torque_nm": ctrl.load_torque_nm,
                            "fb_delay_ms": ctrl.fb_delay_ms,
                            "fb_drop_rate": ctrl.fb_drop_rate,
                            "mute_tx": ctrl.mute_tx,
                            "realism_enabled": ctrl.realism_enabled,
                            "inertia_kg_m2": ctrl.inertia_kg_m2,
                        },
                        "history": {
                            "t": [round(s.t_s, 3) for s in hist_ds],
                            "sp": [round(s.ramped_rpm, 1) for s in hist_ds],
                            "spd": [round(s.true_speed_rpm, 1) for s in hist_ds],
                            "v": [round(s.voltage_v, 2) for s in hist_ds],
                            "i": [round(s.current_a, 2) for s in hist_ds],
                            "load": [round(s.load_nm, 3) for s in hist_ds],
                        },
                    }
                )
                return

            self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self) -> None:
            parsed = urllib.parse.urlparse(self.path)
            if parsed.path != "/api/control":
                self.send_error(HTTPStatus.NOT_FOUND)
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                data = json.loads(self.rfile.read(length).decode("utf-8"))
            except Exception as exc:
                self._send_json({"error": f"Invalid JSON: {exc}"}, status=HTTPStatus.BAD_REQUEST)
                return

            if data.get("action") == "reset":
                ctrl = bench.update_controls(
                    target_rpm=0.0,
                    cmd_mode=CMD_MODE_STOP,
                    ramp_rpm_s=0.0,
                    load_torque_nm=0.0,
                    fb_delay_ms=0.0,
                    fb_drop_rate=0.0,
                    mute_tx=False,
                    realism_enabled=False,
                    inertia_kg_m2=0.001,
                    pending_temp_c=25.0,
                )
                self._send_json({"ok": True, "controls": ctrl.__dict__})
                return

            updates: dict[str, object] = {}
            if "target_rpm" in data:
                updates["target_rpm"] = max(-2000.0, min(2000.0, float(data["target_rpm"])))
            if "cmd_mode" in data:
                updates["cmd_mode"] = CMD_MODE_RUN_PID if int(data["cmd_mode"]) == 1 else CMD_MODE_STOP
            if "ramp_rpm_s" in data:
                updates["ramp_rpm_s"] = max(0.0, min(10000.0, float(data["ramp_rpm_s"])))
            if "load_torque_nm" in data:
                updates["load_torque_nm"] = max(-1.0, min(1.0, float(data["load_torque_nm"])))
            if "fb_delay_ms" in data:
                updates["fb_delay_ms"] = max(0.0, min(200.0, float(data["fb_delay_ms"])))
            if "fb_drop_rate" in data:
                updates["fb_drop_rate"] = max(0.0, min(1.0, float(data["fb_drop_rate"])))
            if "mute_tx" in data:
                updates["mute_tx"] = bool(data["mute_tx"])
            if "realism_enabled" in data:
                updates["realism_enabled"] = bool(data["realism_enabled"])
            if "inertia_kg_m2" in data:
                updates["inertia_kg_m2"] = max(0.0002, min(0.02, float(data["inertia_kg_m2"])))
            if "pending_temp_c" in data:
                updates["pending_temp_c"] = max(20.0, min(150.0, float(data["pending_temp_c"])))

            ctrl = bench.update_controls(**updates)
            self._send_json({"ok": True, "controls": ctrl.__dict__})

    return HilRequestHandler


def main() -> int:
    parser = argparse.ArgumentParser(description="Real-time Web UI dashboard for CAN HIL bench.")
    parser.add_argument("--interface", default="can0", help="SocketCAN interface (default: can0)")
    parser.add_argument("--host", default="0.0.0.0", help="HTTP bind address (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8080, help="HTTP port (default: 8080)")
    args = parser.parse_args()

    bench = LiveHilBench(interface=args.interface)
    print(f"[WEB HIL] Connecting to STM32 ECU on '{args.interface}'...")
    try:
        bench.start()
    except Exception as exc:
        print(f"[ERROR] {exc}", file=sys.stderr)
        return 1

    server = ThreadingHTTPServer((args.host, args.port), make_handler(bench))
    print(f"[WEB HIL] Live Control Desk running at http://10.102.14.9:{args.port} (local: http://127.0.0.1:{args.port})")
    print("[WEB HIL] Press Ctrl+C to send safe STOP and shut down.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[WEB HIL] Shutting down safely...")
    finally:
        server.server_close()
        bench.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
