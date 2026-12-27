#pragma once
#include <Arduino.h>

// The GUI is embedded so the board needs no filesystem or external web assets.
static const char kWebPage[] PROGMEM = R"HTML(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>EDU Wind Tunnel</title>
<style>
:root{font-family:system-ui,sans-serif;color:#17202a;background:#f4f6f8}body{margin:0}header{background:#183b56;color:white;padding:16px 22px;display:flex;align-items:center;gap:16px}header h1{font-size:22px;margin:0}header span{margin-left:auto}main{max-width:1100px;margin:auto;padding:18px}section{background:white;border:1px solid #d7dee5;border-radius:8px;padding:16px;margin-bottom:16px}h2{font-size:18px;margin:0 0 12px}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px}.readout{background:#f4f6f8;padding:10px;border-radius:5px}.readout b{display:block;font-size:20px}.readout small{color:#52606d}.controls{display:flex;flex-wrap:wrap;gap:8px;align-items:end;margin-top:12px}label{display:block;font-size:13px}input,button{font:inherit;padding:8px;border:1px solid #9aa5b1;border-radius:4px}button{cursor:pointer;background:#183b56;color:white;border-color:#183b56}button.secondary{background:white;color:#183b56}button.danger{background:#a61b1b;border-color:#a61b1b}input{width:110px}canvas{width:100%;height:300px;background:#fff;border:1px solid #d7dee5}.console{height:150px;overflow:auto;background:#111827;color:#e5e7eb;padding:10px;white-space:pre-wrap}.row{display:flex;gap:8px;flex-wrap:wrap;align-items:center}.hint{color:#52606d;font-size:13px}.error{color:#a61b1b}.hidden{display:none}
</style>
</head>
<body>
<header><h1>EDU Wind Tunnel</h1><span id="connection">Connecting…</span></header>
<main>
<section><h2>Live measurements</h2><div class="grid">
<div class="readout"><small>Velocity (m/s)</small><b id="velocity">—</b></div>
<div class="readout"><small>Target (m/s)</small><b id="target">—</b></div>
<div class="readout"><small>Fan PWM</small><b id="pwm">—</b></div>
<div class="readout"><small>Differential pressure (Pa)</small><b id="pressure">—</b></div>
<div class="readout"><small>Barometer (Pa)</small><b id="baro">—</b></div>
<div class="readout"><small>Temperature (°C)</small><b id="temperature">—</b></div>
<div class="readout"><small>Air density (kg/m³)</small><b id="density">—</b></div>
<div class="readout"><small>Mode</small><b id="mode">—</b></div>
</div><p class="hint" id="gains">—</p><canvas id="plot" width="1000" height="300" aria-label="Velocity versus time"></canvas></section>
<section><h2>Operation</h2><div class="controls">
<form id="targetForm" class="row"><label>Target m/s <input id="targetInput" type="number" min="0" step="any" required></label><button>Set target</button></form>
<button id="stop" class="danger">STOP (Esc)</button>
</div><div class="controls">
<form id="gainsForm" class="row"><label>Kp <input id="kp" type="number" step="any" required></label><label>Ki <input id="ki" type="number" step="any" required></label><label>Kd <input id="kd" type="number" step="any" required></label><button>Set gains</button></form>
<form id="averageForm" class="row"><label>Average N <input id="average" type="number" min="1" max="50" step="1" required></label><button>Set average</button></form>
</div><div class="controls"><button id="relayTune" class="secondary">Relay tune</button><button id="stune" class="secondary">sTune</button><button id="calibrate" class="secondary">Calibrate pressure</button><button id="help" class="secondary">Help</button></div><p class="hint">Calibration stops the fan and takes about 23 seconds. During a tune, only stop and status are accepted.</p></section>
<section><h2>Network (Wi-Fi)</h2><div class="grid"><div class="readout"><small>State</small><b id="wifiState">—</b></div><div class="readout"><small>Address</small><b id="wifiIp">—</b></div><div class="readout"><small>Signal</small><b id="wifiRssi">—</b></div></div>
<div class="controls"><label>Command token <input id="commandToken" type="password" maxlength="63" autocomplete="off"></label></div><p class="hint" id="wifiMessage">Set the command token over USB serial with <code>wifi token &lt;value&gt;</code>. Wi-Fi setup changes are USB-serial only: <code>wifi ssid &lt;name&gt;</code>, <code>wifi pass [password]</code>, <code>wifi on</code>.</p></section>
<section><h2>Command console</h2><div id="console" class="console" aria-live="polite"></div><div class="controls"><input id="commandInput" style="width:70%" placeholder="command, e.g. status or help" aria-label="Command"><button id="sendCommand">Send</button></div></section>
</main>
<script>
"use strict";
const $ = id => document.getElementById(id);
let samples = [], lastTime = null, polling = false;
function parseStatus(text) {
  const out = {};
  for (const part of text.trim().replace(/^STATUS\|/, "").split("|")) {
    const at = part.indexOf("="); if (at > 0) out[part.slice(0, at)] = part.slice(at + 1);
  }
  return out;
}
function drawPlot() {
  const canvas = $("plot"), ctx = canvas.getContext("2d");
  const w = canvas.width, h = canvas.height, left = 58, right = 18, top = 18, bottom = 42;
  ctx.clearRect(0, 0, w, h); ctx.fillStyle = "#fff"; ctx.fillRect(0, 0, w, h);
  if (samples.length < 2) { ctx.fillStyle = "#52606d"; ctx.fillText("Waiting for velocity samples…", left, h / 2); return; }
  const times = samples.map(s => s.t), values = samples.map(s => s.v);
  let t0 = Math.min(...times), t1 = Math.max(...times), v0 = Math.min(...values), v1 = Math.max(...values);
  if (t1 === t0) t1 = t0 + 1; if (v1 === v0) { v0 = Math.max(0, v0 - 1); v1 += 1; }
  const pad = (v1 - v0) * .1; v0 = Math.max(0, v0 - pad); v1 += pad;
  const x = t => left + (t - t0) / (t1 - t0) * (w - left - right);
  const y = v => top + (v1 - v) / (v1 - v0) * (h - top - bottom);
  ctx.strokeStyle = "#d7dee5"; ctx.fillStyle = "#52606d"; ctx.font = "13px system-ui";
  for (let i = 0; i <= 4; i++) { const v = v0 + (v1 - v0) * i / 4, yy = y(v); ctx.beginPath(); ctx.moveTo(left, yy); ctx.lineTo(w - right, yy); ctx.stroke(); ctx.fillText(v.toFixed(1), 5, yy + 4); }
  ctx.fillText(t0.toFixed(0) + " s", left, h - 12); ctx.fillText(t1.toFixed(0) + " s", w - right - 45, h - 12);
  ctx.strokeStyle = "#183b56"; ctx.lineWidth = 2; ctx.beginPath(); samples.forEach((s, i) => i ? ctx.lineTo(x(s.t), y(s.v)) : ctx.moveTo(x(s.t), y(s.v))); ctx.stroke();
  ctx.fillStyle = "#183b56"; ctx.fillText("velocity (m/s)", left, 13);
}
function render(s) {
  $("velocity").textContent = s.V || "—"; $("target").textContent = s.SP || "—"; $("pwm").textContent = s.PWM || "—";
  $("pressure").textContent = s.P || "—"; $("baro").textContent = s.Baro || "—"; $("temperature").textContent = s.Temp || "—";
  $("density").textContent = s.Density || "—"; $("mode").textContent = s.Mode || "—";
  $("gains").textContent = "Kp " + (s.Kp || "—") + " · Ki " + (s.Ki || "—") + " · Kd " + (s.Kd || "—") + " · average " + (s.Avg || "—");
  $("wifiState").textContent = s.WIFI || "—"; $("wifiIp").textContent = s.IP || "—"; $("wifiRssi").textContent = s.RSSI ? s.RSSI + " dBm" : "—";
  const t = Number(s.t); if (Number.isFinite(t) && t !== lastTime) { samples.push({t, v: Number(s.V) || 0}); if (samples.length > 120) samples.shift(); lastTime = t; }
  drawPlot();
}
async function poll() {
  if (polling) return; polling = true;
  try { const r = await fetch("/api/state", {cache: "no-store", headers: {"X-EDU-Wind-Tunnel": $("commandToken").value}}); if (!r.ok) throw new Error(await r.text()); const s = parseStatus(await r.text()); $("connection").textContent = "Connected"; render(s); }
  catch (e) { $("connection").textContent = "Disconnected"; }
  finally { polling = false; }
}
function log(text) { const box = $("console"); box.textContent += text + (text.endsWith("\n") ? "" : "\n"); box.scrollTop = box.scrollHeight; }
async function command(line, show = true) {
  const r = await fetch("/api/command", {method: "POST", headers: {"Content-Type": "text/plain", "X-EDU-Wind-Tunnel": $("commandToken").value}, body: line});
  const text = await r.text(); if (!r.ok) throw new Error(text); if (show) log(text); return text;
}
async function run(line) { try { await command(line); await poll(); } catch (e) { log("ERR " + e.message); } }
$("targetForm").addEventListener("submit", e => { e.preventDefault(); run($("targetInput").value); });
$("gainsForm").addEventListener("submit", e => { e.preventDefault(); run("tune " + $("kp").value + " " + $("ki").value + " " + $("kd").value); });
$("averageForm").addEventListener("submit", e => { e.preventDefault(); run("avg " + $("average").value); });
$("stop").addEventListener("click", () => run("stop")); $("relayTune").addEventListener("click", () => run("tune")); $("stune").addEventListener("click", () => run("stune"));
$("calibrate").addEventListener("click", () => { if (confirm("Stop the fan and calibrate the pressure sensor?")) run("recal"); });
$("help").addEventListener("click", () => run("help")); $("sendCommand").addEventListener("click", () => { const line = $("commandInput").value; if (line) { $("commandInput").value = ""; run(line); } });
$("commandInput").addEventListener("keydown", e => { if (e.key === "Enter") { e.preventDefault(); $("sendCommand").click(); } });
document.addEventListener("keydown", e => { if (e.key === "Escape") run("stop"); });
$("commandToken").addEventListener("change", poll);
poll(); setInterval(poll, 1000);
</script>
</body>
</html>)HTML";
static const size_t kWebPageLen = sizeof(kWebPage) - 1;
