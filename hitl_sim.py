#!/usr/bin/env python3
"""Hardware-in-the-Loop (HITL) 2D Top-View Simulator & LTL Mission Controller.

Loads a SatEX task JSON (default: cover_pick_place_task.json), renders the
workspace regions, planned waypoints, LTL specification, and live pickup/drop
operating modes in a 2D top-view browser UI. A laptop-hosted TCP server sends
F/B/L/R/S/Z drive and P/D/C/Q/M/H arm commands to a Raspberry Pi client, which
forwards them over UART to Lab16_Tach_UART. A second TCP connection returns
10 Hz (X, Y, Theta) odometry and arm status lines.

Usage:
  python3 hitl_sim.py                          # TCP server on 127.0.0.1
  python3 hitl_sim.py --tcp-host 0.0.0.0       # allow Raspberry Pi connections
  python3 hitl_sim.py -t reach_task.json       # run a specific task file
  python3 hitl_sim.py --demo                   # offline simulation, no TCP
"""

import argparse
import http.server
import json
import math
import os
import queue
import re
import socket
import socketserver
import subprocess
import sys
import tempfile
import threading
import time
import webbrowser

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_SPRITE = os.path.join(SCRIPT_DIR, "rslk_top_view.png")
FALLBACK_SPRITE = os.path.join(os.path.dirname(SCRIPT_DIR), "datasheets", "Romi ChassisTopView.png")
COVER_PICK_PLACE_TASK = os.path.join(SCRIPT_DIR, "cover_pick_place_task.json")
REACH_TASK = os.path.join(SCRIPT_DIR, "reach_task.json")
REACH_AVOID_TASK = os.path.join(SCRIPT_DIR, "reach_avoid_task.json")
DEFAULT_TASK = COVER_PICK_PLACE_TASK
DEFAULT_SATEX_BIN = os.path.join(SCRIPT_DIR, "planning", "satex-modern", ".venv", "bin", "satex")

ODOM_RE = re.compile(
    r"X=\s*([-+]?\d+(?:\.\d+)?)\s*cm,\s*"
    r"Y=\s*([-+]?\d+(?:\.\d+)?)\s*cm,\s*"
    r"Th(?:eta)?=\s*([-+]?\d+(?:\.\d+)?)\s*deg"
    r"(?:.*?L=\s*([-+]?\d+),\s*R=\s*([-+]?\d+))?"
)

HTML_PAGE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>TI-RSLK MAX — HITL LTL Cover Pick &amp; Place Simulator</title>
<style>
  :root {
    --bg: #0f172a;
    --panel: #1e293b;
    --border: #334155;
    --text: #f1f5f9;
    --muted: #94a3b8;
    --accent: #38bdf8;
    --good: #22c55e;
    --warn: #f59e0b;
    --purple: #a855f7;
    --danger: #ef4444;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    background: var(--bg);
    color: var(--text);
    display: flex;
    height: 100vh;
    overflow: hidden;
  }
  #canvas-wrap {
    flex: 1;
    position: relative;
    background: #0b1120;
  }
  canvas {
    display: block;
    width: 100%;
    height: 100%;
  }
  #sidebar {
    width: 340px;
    background: var(--panel);
    border-left: 1px solid var(--border);
    padding: 14px;
    display: flex;
    flex-direction: column;
    gap: 10px;
    overflow-y: auto;
  }
  h1 { font-size: 16px; font-weight: 700; }
  .sub { font-size: 12px; color: var(--muted); margin-top: 2px; }
  .badge {
    display: inline-flex;
    align-items: center;
    gap: 6px;
    font-size: 12px;
    padding: 4px 10px;
    border-radius: 999px;
    background: #0f172a;
    border: 1px solid var(--border);
    width: fit-content;
  }
  .dot { width: 8px; height: 8px; border-radius: 50%; background: var(--warn); }
  .dot.live { background: var(--good); box-shadow: 0 0 8px var(--good); }
  .card {
    background: #0f172a;
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 10px;
  }
  .card-title {
    font-size: 11px;
    text-transform: uppercase;
    letter-spacing: 0.7px;
    color: var(--muted);
    margin-bottom: 7px;
  }
  .grid2 { display: grid; grid-template-columns: 1fr 1fr; gap: 7px; }
  .metric-label { font-size: 11px; color: var(--muted); }
  .metric-val {
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
    font-size: 16px;
    font-weight: 700;
    color: var(--accent);
    margin-top: 1px;
  }
  .mode-banner {
    padding: 8px 10px;
    border-radius: 8px;
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
    font-size: 12px;
    font-weight: 700;
    letter-spacing: 0.4px;
    text-align: center;
    border: 1px solid var(--border);
    background: #1e293b;
    color: var(--accent);
    margin-bottom: 8px;
    transition: all 0.2s ease;
  }
  .mode-banner.mode-IDLE { background: #1e293b; border-color: #38bdf8; color: #38bdf8; }
  .mode-banner.mode-PICKING {
    background: rgba(245, 158, 11, 0.2);
    border-color: #f59e0b;
    color: #fbbf24;
    animation: pulse-mode 1s infinite;
  }
  .mode-banner.mode-HOLDING {
    background: rgba(168, 85, 247, 0.2);
    border-color: #a855f7;
    color: #d8b4fe;
  }
  .mode-banner.mode-DROPPING {
    background: rgba(34, 197, 94, 0.2);
    border-color: #22c55e;
    color: #4ade80;
    animation: pulse-mode 1s infinite;
  }
  .mode-banner.mode-FAULT {
    background: rgba(239, 68, 68, 0.22);
    border-color: #ef4444;
    color: #fca5a5;
  }
  @keyframes pulse-mode {
    0%, 100% { box-shadow: 0 0 0 0 rgba(255, 255, 255, 0.15); }
    50% { box-shadow: 0 0 12px 2px rgba(255, 255, 255, 0.18); }
  }
  .checklist {
    display: flex;
    flex-direction: column;
    gap: 5px;
    margin-bottom: 8px;
  }
  .chk-item {
    display: flex;
    justify-content: space-between;
    align-items: center;
    font-size: 11px;
    padding: 5px 8px;
    border-radius: 6px;
    background: #1e293b;
    border: 1px solid #334155;
  }
  .chk-badge {
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
    font-size: 10px;
    font-weight: 700;
    padding: 2px 6px;
    border-radius: 999px;
  }
  .chk-waiting { background: #334155; color: #cbd5e1; }
  .chk-picked { background: rgba(168, 85, 247, 0.25); color: #d8b4fe; border: 1px solid #a855f7; }
  .chk-delivered { background: rgba(34, 197, 94, 0.25); color: #86efac; border: 1px solid #22c55e; }
  .btn-row { display: flex; gap: 6px; flex-wrap: wrap; }
  .arm-grid {
    display: grid;
    grid-template-columns: repeat(3, 1fr);
    gap: 5px;
  }
  button {
    background: #1e293b;
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 6px 10px;
    font-size: 12px;
    font-weight: 600;
    cursor: pointer;
    transition: background 0.15s;
  }
  button:hover { background: #334155; }
  button.primary { background: #0284c7; border-color: #38bdf8; flex: 1; }
  button.primary:hover { background: #0369a1; }
  button.danger { background: #7f1d1d; border-color: #ef4444; }
  button.danger:hover { background: #991b1b; }
  button.warn { background: #78350f; border-color: #f59e0b; color: #fde68a; }
  button.warn:hover { background: #92400e; }
  button.good { background: #14532d; border-color: #22c55e; color: #bbf7d0; }
  button.good:hover { background: #166534; }
  .dpad {
    display: grid;
    grid-template-columns: repeat(3, 1fr);
    gap: 6px;
    margin-top: 6px;
  }
  label.chk {
    display: flex;
    align-items: center;
    gap: 8px;
    font-size: 12px;
    color: var(--text);
    cursor: pointer;
    margin-top: 4px;
  }
  .log {
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
    font-size: 11px;
    color: var(--muted);
    line-height: 1.4;
    max-height: 110px;
    overflow-y: auto;
    white-space: pre-wrap;
  }
</style>
</head>
<body>
  <div id="canvas-wrap">
    <canvas id="arena"></canvas>
  </div>

  <aside id="sidebar">
    <div>
      <h1>TI-RSLK MAX HITL Sim</h1>
      <div class="sub">LTL Cover Pick-and-Place &amp; PID Controller</div>
    </div>

    <div class="badge">
      <span class="dot" id="status-dot"></span>
      <span id="status-text">Connecting...</span>
    </div>

    <div class="card">
      <div class="card-title">Operating Mode &amp; Arm State</div>
      <div class="mode-banner mode-IDLE" id="mode-banner">IDLE / DRIVE MODE</div>
      <div class="checklist" id="mission-checklist" style="display:none"></div>
      <div class="arm-grid">
        <button class="warn" id="btn-pick">Pick (P)</button>
        <button class="good" id="btn-drop">Drop (D)</button>
        <button id="btn-cycle">Cycle (C)</button>
        <button id="btn-query">Query (Q)</button>
        <button id="btn-home-arm">Home (H)</button>
        <button id="btn-recover">Recover (M)</button>
      </div>
    </div>

    <div class="card">
      <div class="card-title">Pose &amp; Telemetry</div>
      <div class="grid2">
        <div>
          <div class="metric-label">X (East +)</div>
          <div class="metric-val" id="val-x">0.0 cm</div>
        </div>
        <div>
          <div class="metric-label">Y (North +)</div>
          <div class="metric-val" id="val-y">0.0 cm</div>
        </div>
        <div>
          <div class="metric-label">Theta (Heading)</div>
          <div class="metric-val" id="val-th">90.0°</div>
        </div>
        <div>
          <div class="metric-label">Msg Rate</div>
          <div class="metric-val" id="val-hz">0.0 Hz</div>
        </div>
        <div>
          <div class="metric-label">Left / Right Steps</div>
          <div class="metric-val" id="val-steps" style="font-size:14px">0 / 0</div>
        </div>
        <div>
          <div class="metric-label">Last Robot Tx</div>
          <div class="metric-val" id="val-tx" style="color:#f59e0b;font-size:14px">—</div>
        </div>
      </div>
    </div>

    <div class="card">
      <div class="card-title">LTL Task &amp; Drive Control</div>
      <select id="sel-task" style="width:100%;margin-bottom:8px;padding:6px 8px;border-radius:6px;background:#1e293b;color:#f1f5f9;border:1px solid #334155;font-size:12px;">
        <option value="vision-delivery">Camera Discovery + Stock Deliveries</option>
        <option value="cover-pick-place">Cover Pick &amp; Place (Order-Free, 3 Places)</option>
        <option value="reach">Simple Reach — F (r1 in goal)</option>
        <option value="reach-avoid">Reach-Avoid — F (goal) &amp; G !(obstacle)</option>
      </select>
      <div class="btn-row">
        <button class="primary" id="btn-run-reach">Run LTL Task</button>
        <button class="danger" id="btn-stop">Stop (S)</button>
      </div>
      <div class="dpad">
        <button id="btn-zero">Zero (Z)</button>
        <button id="btn-fwd">Fwd (F)</button>
        <div></div>
        <button id="btn-left">Left (L)</button>
        <button id="btn-back">Back (B)</button>
        <button id="btn-right">Right (R)</button>
      </div>
    </div>

    <div class="card" id="vision-card" style="display:none">
      <div class="card-title">Simulated onboard camera</div>
      <img id="vision-frame" style="width:100%;border-radius:6px" alt="Actual RGB and ArUco detector output" />
      <div id="vision-status" class="sub"></div>
      <div id="map-status" class="sub"></div>
      <div class="sub">4 cubes per source. Solid = seen; faded = remembered. Recipient cubes are never stock.</div>
      <label class="chk"><input type="checkbox" id="show-truth"> Show simulator truth (debug only)</label>
      <a href="/vision-map" download="remembered-map.json">Download remembered map</a>
      <div class="sub">Camera + ideal odometry; synthetic calibration. Not visual SLAM.</div>
    </div>
    <div class="card">
      <div class="card-title">View Controls</div>
      <label class="chk">
        <input type="checkbox" id="chk-follow" />
        Follow Robot
      </label>
      <div class="btn-row" style="margin-top:8px">
        <button id="btn-clear">Clear Trail</button>
        <button id="btn-reset-view">Reset Camera</button>
      </div>
    </div>

    <div class="card">
      <div class="card-title">Robot Telemetry (<span id="val-cnt">0</span> msgs)</div>
      <div class="log" id="uart-log">Waiting for telemetry...</div>
    </div>
  </aside>

<script>
const canvas = document.getElementById("arena");
const ctx = canvas.getContext("2d");

const robotImg = new Image();
let robotImgLoaded = false;
robotImg.onload = () => { robotImgLoaded = true; };
robotImg.src = "/robot.png";

const tagImages = [0,1,2,3].map(() => new Image());
let vision = null;
setInterval(async () => {
  if (state.task?.task_id !== 'vision-delivery') {document.getElementById('vision-card').style.display='none';return;}
  tagImages.forEach((im,i)=>{if(!im.src)im.src=`/tag/${i}.png`;});
  try {vision=await (await fetch('/vision-state')).json();
    document.getElementById('vision-card').style.display='block';
    document.getElementById('vision-frame').src='/vision.jpg?t='+Date.now();
    const placed=vision.results.map(r=>`${r.color} → ID${r.tag_id}: inside square, ${r.facing_error_deg.toFixed(1)}°`).join(' | ');
    document.getElementById('vision-status').textContent=`Seed ${vision.seed} | seen IDs: ${vision.seen_ids.join(', ') || 'none'} | ${vision.status}${placed?' | '+placed:''}`;
    document.getElementById('map-status').textContent=`Remembered: ${vision.remembered}/16 | Source stock: red ${vision.stock.red}, green ${vision.stock.green}, blue ${vision.stock.blue} | Camera frames: ${vision.frames}`;
  } catch(e) {}
}, 400);

const ROBOT_WIDTH_CM = 14.9;
const ROBOT_HEIGHT_CM = 16.3;

const state = {
  x: 0.0,
  y: 0.0,
  theta: 90.0,
  left: 0,
  right: 0,
  trail: [{ x: 0.0, y: 0.0 }],
  pxPerCm: 5.5,
  camX: 0.0,
  camY: 28.0,
  timestamps: [],
  msgCount: 0,
  hz: 0.0,
  task: null,
  taskStatus: "READY",
  goalReached: false,
  lastTx: "—",
  arm: {
    mode: "IDLE",
    carrying: false,
    carried_from: null,
    items: {},
    delivered_count: 0,
    total_items: 0,
    mission_complete: false,
  },
};

function fitCameraToTask(t) {
  if (!t || !t.regions) return;
  const focus = t.regions.filter((r) => r.role !== "arena");
  const list = focus.length > 0 ? focus : t.regions;
  let xMin = Infinity, xMax = -Infinity, yMin = Infinity, yMax = -Infinity;
  for (const r of list) {
    xMin = Math.min(xMin, r.bounds.x_min);
    xMax = Math.max(xMax, r.bounds.x_max);
    yMin = Math.min(yMin, r.bounds.y_min);
    yMax = Math.max(yMax, r.bounds.y_max);
  }
  xMin = Math.min(xMin, 0); xMax = Math.max(xMax, 0);
  yMin = Math.min(yMin, 0); yMax = Math.max(yMax, 0);
  state.camX = (xMin + xMax) / 2;
  state.camY = (yMin + yMax) / 2;
  const spanX = Math.max(40, xMax - xMin + 30);
  const spanY = Math.max(40, yMax - yMin + 35);
  const w = canvas.clientWidth || 800;
  const h = canvas.clientHeight || 600;
  state.pxPerCm = Math.max(2.5, Math.min(9.0, Math.min(w / spanX, h / spanY) * 0.85));
}

function updateArmUI() {
  for(const id of ['btn-pick','btn-drop','btn-cycle']) {
    document.getElementById(id).disabled=state.task?.task_id==='vision-delivery';
  }
  const banner = document.getElementById("mode-banner");
  const arm = state.arm || { mode: "IDLE", items: {} };
  const mode = arm.mode || "IDLE";
  banner.className = `mode-banner mode-${mode}`;
  if (mode === "PICKING") {
    banner.textContent = "PICKUP MODE (COMMAND: P)";
  } else if (mode === "DROPPING") {
    banner.textContent = "DROP MODE (COMMAND: D)";
  } else if (mode === "HOLDING") {
    const src = arm.carried_from ? ` (${arm.carried_from.toUpperCase()})` : "";
    banner.textContent = `CARRYING OBJECT${src}`;
  } else if (mode === "FAULT") {
    banner.textContent = "ARM FAULT (PRESS M TO RECOVER)";
  } else if (arm.mission_complete) {
    banner.textContent = `MISSION COMPLETE ✓ (${arm.delivered_count}/${arm.total_items})`;
  } else {
    banner.textContent = "IDLE / DRIVE MODE";
  }

  const chkEl = document.getElementById("mission-checklist");
  const itemKeys = Object.keys(arm.items || {});
  if (itemKeys.length > 0) {
    chkEl.style.display = "flex";
    chkEl.innerHTML = itemKeys
      .map((k, idx) => {
        const st = arm.items[k] || "waiting";
        const cls = st === "delivered" ? "chk-delivered" : (st === "picked" ? "chk-picked" : "chk-waiting");
        const txt = st === "delivered" ? "DELIVERED ✓" : (st === "picked" ? "CARRYING" : "WAITING");
        const label = state.task?.task_id === 'vision-delivery' ? state.task.stages[idx].label : `${k.toUpperCase()} → HOME`;
        return `<div class="chk-item"><span>#${idx + 1}: ${label}</span><span class="chk-badge ${cls}">${txt}</span></div>`;
      })
      .join("");
  } else {
    chkEl.style.display = "none";
    chkEl.innerHTML = "";
  }
}

fetch("/state")
  .then((r) => r.json())
  .then((data) => {
    if (data.task) {
      state.task = data.task;
      if (data.task.task_id) {
        document.getElementById("sel-task").value = data.task.task_id;
      }
      fitCameraToTask(data.task);
    }
    if (data.arm_state) {
      state.arm = data.arm_state;
      updateArmUI();
    }
  })
  .catch(() => {});

function sendControl(body) {
  fetch("/control", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  }).catch(() => {});
}

document.getElementById("sel-task").onchange = (e) => {
  sendControl({ action: "select_task", task: e.target.value });
};
document.getElementById("btn-run-reach").onclick = () => sendControl({ action: "run_reach" });
document.getElementById("btn-stop").onclick = () => sendControl({ action: "stop_reach" });
document.getElementById("btn-fwd").onclick = () => sendControl({ cmd: "F" });
document.getElementById("btn-back").onclick = () => sendControl({ cmd: "B" });
document.getElementById("btn-left").onclick = () => sendControl({ cmd: "L" });
document.getElementById("btn-right").onclick = () => sendControl({ cmd: "R" });
document.getElementById("btn-zero").onclick = () => {
  state.trail = [{ x: 0.0, y: 0.0 }];
  state.goalReached = false;
  state.taskStatus = "READY";
  sendControl({ cmd: "Z" });
};
document.getElementById("btn-pick").onclick = () => sendControl({ cmd: "P" });
document.getElementById("btn-drop").onclick = () => sendControl({ cmd: "D" });
document.getElementById("btn-cycle").onclick = () => sendControl({ cmd: "C" });
document.getElementById("btn-query").onclick = () => sendControl({ cmd: "Q" });
document.getElementById("btn-home-arm").onclick = () => sendControl({ cmd: "H" });
document.getElementById("btn-recover").onclick = () => sendControl({ cmd: "M" });

function resize() {
  const wrap = document.getElementById("canvas-wrap");
  const dpr = window.devicePixelRatio || 1;
  canvas.width = wrap.clientWidth * dpr;
  canvas.height = wrap.clientHeight * dpr;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
}
window.addEventListener("resize", resize);
resize();

let dragging = false, lastMX = 0, lastMY = 0;
canvas.addEventListener("mousedown", (e) => {
  dragging = true; lastMX = e.clientX; lastMY = e.clientY;
});
window.addEventListener("mouseup", () => { dragging = false; });
window.addEventListener("mousemove", (e) => {
  if (!dragging) return;
  state.camX -= (e.clientX - lastMX) / state.pxPerCm;
  state.camY += (e.clientY - lastMY) / state.pxPerCm;
  lastMX = e.clientX; lastMY = e.clientY;
});
canvas.addEventListener("wheel", (e) => {
  e.preventDefault();
  state.pxPerCm = Math.max(2.0, Math.min(25.0, state.pxPerCm * (e.deltaY < 0 ? 1.1 : 0.9)));
}, { passive: false });

document.getElementById("btn-clear").onclick = () => {
  state.trail = [{ x: state.x, y: state.y }];
};
document.getElementById("btn-reset-view").onclick = () => {
  if (state.task) {
    fitCameraToTask(state.task);
  } else {
    state.camX = 0.0; state.camY = 28.0; state.pxPerCm = 5.5;
  }
};

function worldToScreen(wx, wy) {
  const w = canvas.clientWidth;
  const h = canvas.clientHeight;
  return {
    sx: w / 2 + (wx - state.camX) * state.pxPerCm,
    sy: h / 2 - (wy - state.camY) * state.pxPerCm,
  };
}

function inBounds(x, y, b) {
  return x >= b.x_min && x <= b.x_max && y >= b.y_min && y <= b.y_max;
}

function drawRoundedPill(cx, cy, text, bgColor, borderColor, textColor) {
  ctx.save();
  ctx.font = "bold 11px ui-monospace, SFMono-Regular, Menlo, monospace";
  const padX = 8;
  const tw = ctx.measureText(text).width;
  const bw = tw + padX * 2;
  const bh = 20;
  ctx.fillStyle = bgColor;
  ctx.strokeStyle = borderColor;
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.roundRect(cx - bw / 2, cy - bh / 2, bw, bh, 999);
  ctx.fill();
  ctx.stroke();
  ctx.fillStyle = textColor;
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.fillText(text, cx, cy + 0.5);
  ctx.restore();
}

function wrapLines(text, maxWidth) {
  const words = text.split(" ");
  const lines = [];
  let current = "";
  for (const word of words) {
    const candidate = current ? `${current} ${word}` : word;
    if (ctx.measureText(candidate).width > maxWidth && current) {
      lines.push(current);
      current = word;
    } else {
      current = candidate;
    }
  }
  if (current) lines.push(current);
  return lines;
}

function draw() {
  const w = canvas.clientWidth;
  const h = canvas.clientHeight;
  const nowMs = performance.now();
  ctx.clearRect(0, 0, w, h);

  if (document.getElementById("chk-follow").checked) {
    state.camX = state.x; state.camY = state.y;
  }

  // 1. Grid
  const stepCm = 10;
  const halfW = w / (2 * state.pxPerCm);
  const halfH = h / (2 * state.pxPerCm);
  const minX = Math.floor((state.camX - halfW) / stepCm) * stepCm;
  const maxX = Math.ceil((state.camX + halfW) / stepCm) * stepCm;
  const minY = Math.floor((state.camY - halfH) / stepCm) * stepCm;
  const maxY = Math.ceil((state.camY + halfH) / stepCm) * stepCm;

  ctx.lineWidth = 1;
  ctx.font = "11px ui-monospace, monospace";
  ctx.fillStyle = "#475569";

  for (let gx = minX; gx <= maxX; gx += stepCm) {
    const { sx } = worldToScreen(gx, 0);
    ctx.strokeStyle = gx === 0 ? "#475569" : (gx % 20 === 0 ? "#1e293b" : "#141d31");
    ctx.beginPath(); ctx.moveTo(sx, 0); ctx.lineTo(sx, h); ctx.stroke();
    if (gx % 20 === 0) ctx.fillText(`${gx}cm`, sx + 4, h - 8);
  }
  for (let gy = minY; gy <= maxY; gy += stepCm) {
    const { sy } = worldToScreen(0, gy);
    ctx.strokeStyle = gy === 0 ? "#475569" : (gy % 20 === 0 ? "#1e293b" : "#141d31");
    ctx.beginPath(); ctx.moveTo(0, sy); ctx.lineTo(w, sy); ctx.stroke();
    if (gy % 20 === 0) ctx.fillText(`${gy}cm`, 8, sy - 4);
  }

  // 2. Task Regions (Goal / Start / Home Base / Pickup Places) + Obstacles + Planned Waypoints
  if (state.task) {
    const items = (state.arm && state.arm.items) || {};
    for (const reg of state.task.regions || []) {
      if (reg.role === "arena") continue;
      const b = reg.bounds;
      const tl = worldToScreen(b.x_min, b.y_max);
      const br = worldToScreen(b.x_max, b.y_min);
      const rw = br.sx - tl.sx;
      const rh = br.sy - tl.sy;
      const cx = (tl.sx + br.sx) / 2;
      const cy = (tl.sy + br.sy) / 2;

      ctx.save();
      if (reg.role === "goal") {
        const reached = state.goalReached || inBounds(state.x, state.y, b);
        if (reached) state.goalReached = true;
        ctx.fillStyle = reached ? "rgba(34, 197, 94, 0.28)" : "rgba(34, 197, 94, 0.14)";
        ctx.strokeStyle = reached ? "#4ade80" : "#22c55e";
        ctx.lineWidth = reached ? 3 : 2;
        ctx.fillRect(tl.sx, tl.sy, rw, rh);
        ctx.strokeRect(tl.sx, tl.sy, rw, rh);
        ctx.fillStyle = reached ? "#86efac" : "#4ade80";
        ctx.font = "bold 12px sans-serif";
        ctx.fillText(reached ? "GOAL REACHED ✓" : "GOAL AREA", tl.sx + 8, tl.sy + 18);
      } else if (reg.role === "home") {
        const dropping = state.arm && state.arm.mode === "DROPPING";
        ctx.fillStyle = dropping ? "rgba(34, 197, 94, 0.26)" : "rgba(56, 189, 248, 0.13)";
        ctx.strokeStyle = dropping ? "#4ade80" : "#38bdf8";
        ctx.lineWidth = dropping ? 3 : 2;
        ctx.fillRect(tl.sx, tl.sy, rw, rh);
        ctx.strokeRect(tl.sx, tl.sy, rw, rh);
        ctx.fillStyle = dropping ? "#86efac" : "#7dd3fc";
        ctx.font = "bold 11px sans-serif";
        ctx.fillText("HOME BASE (DROP)", tl.sx + 6, tl.sy + 16);

        // Draw delivered object badges inside Home Base
        const deliveredKeys = Object.keys(items).filter((k) => items[k] === "delivered");
        deliveredKeys.forEach((k, idx) => {
          const bx = tl.sx + 18 + idx * 22;
          const by = br.sy - 16;
          ctx.fillStyle = "#22c55e";
          ctx.beginPath();
          ctx.arc(bx, by, 8, 0, Math.PI * 2);
          ctx.fill();
          ctx.fillStyle = "#052e16";
          ctx.font = "bold 10px ui-monospace, monospace";
          ctx.textAlign = "center";
          ctx.textBaseline = "middle";
          ctx.fillText(k.replace("place", ""), bx, by + 0.5);
        });
      } else if (reg.role === "pickup") {
        const itemState = items[reg.name] || "waiting";
        if (itemState === "delivered") {
          ctx.fillStyle = "rgba(34, 197, 94, 0.10)";
          ctx.strokeStyle = "#22c55e";
          ctx.lineWidth = 1.5;
          ctx.setLineDash([5, 5]);
        } else if (itemState === "picked") {
          ctx.fillStyle = "rgba(168, 85, 247, 0.14)";
          ctx.strokeStyle = "#a855f7";
          ctx.lineWidth = 2;
          ctx.setLineDash([5, 5]);
        } else {
          ctx.fillStyle = "rgba(245, 158, 11, 0.16)";
          ctx.strokeStyle = "#f59e0b";
          ctx.lineWidth = 2;
        }
        ctx.fillRect(tl.sx, tl.sy, rw, rh);
        ctx.strokeRect(tl.sx, tl.sy, rw, rh);
        ctx.setLineDash([]);

        ctx.fillStyle = itemState === "delivered" ? "#86efac" : (itemState === "picked" ? "#d8b4fe" : "#fcd34d");
        ctx.font = "bold 11px sans-serif";
        const tag = reg.name.toUpperCase() + (itemState === "delivered" ? " ✓" : "");
        ctx.fillText(tag, tl.sx + 6, tl.sy + 16);

        // Object token inside pickup zone while waiting
        if (itemState === "waiting" && state.task.task_id !== 'vision-delivery') {
          const num = reg.name.replace(/[^0-9]/g, "") || "•";
          ctx.fillStyle = "#f59e0b";
          ctx.strokeStyle = "#fef3c7";
          ctx.lineWidth = 1.5;
          ctx.beginPath();
          ctx.roundRect(cx - 12, cy - 8, 24, 20, 4);
          ctx.fill();
          ctx.stroke();
          ctx.fillStyle = "#0f172a";
          ctx.font = "bold 10px ui-monospace, monospace";
          ctx.textAlign = "center";
          ctx.textBaseline = "middle";
          ctx.fillText(`O${num}`, cx, cy + 2);
        }
      } else {
        ctx.fillStyle = "rgba(148, 163, 184, 0.08)";
        ctx.strokeStyle = "#64748b";
        ctx.lineWidth = 1.5;
        ctx.setLineDash([5, 5]);
        ctx.fillRect(tl.sx, tl.sy, rw, rh);
        ctx.strokeRect(tl.sx, tl.sy, rw, rh);
        ctx.fillStyle = "#94a3b8";
        ctx.font = "bold 12px sans-serif";
        ctx.fillText(reg.name.toUpperCase(), tl.sx + 8, tl.sy + 18);
      }
      ctx.restore();
    }

    // Obstacles (Avoid regions)
    for (const obs of state.task.obstacles || []) {
      const b = obs.bounds;
      const tl = worldToScreen(b.x_min, b.y_max);
      const br = worldToScreen(b.x_max, b.y_min);
      const rw = br.sx - tl.sx;
      const rh = br.sy - tl.sy;
      ctx.save();
      ctx.fillStyle = "rgba(239, 68, 68, 0.22)";
      ctx.strokeStyle = "#ef4444";
      ctx.lineWidth = 2;
      ctx.fillRect(tl.sx, tl.sy, rw, rh);
      ctx.strokeRect(tl.sx, tl.sy, rw, rh);
      ctx.fillStyle = "#fca5a5";
      ctx.font = "bold 11px sans-serif";
      ctx.fillText("OBSTACLE", tl.sx + 6, tl.sy + 16);
      ctx.restore();
    }

    // Planned SatEX Waypoints
    const wps = state.task.waypoints || [];
    if (wps.length > 1) {
      ctx.save();
      ctx.setLineDash([6, 6]);
      ctx.strokeStyle = "#f59e0b";
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      const p0 = worldToScreen(wps[0][0], wps[0][1]);
      ctx.moveTo(p0.sx, p0.sy);
      for (let i = 1; i < wps.length; i++) {
        const p = worldToScreen(wps[i][0], wps[i][1]);
        ctx.lineTo(p.sx, p.sy);
      }
      ctx.stroke();
      ctx.setLineDash([]);
      for (let i = 0; i < wps.length; i++) {
        const p = worldToScreen(wps[i][0], wps[i][1]);
        ctx.fillStyle = "#f59e0b";
        ctx.beginPath();
        ctx.arc(p.sx, p.sy, 3.5, 0, Math.PI * 2);
        ctx.fill();
        ctx.fillStyle = "#fcd34d";
        ctx.font = "10px ui-monospace, monospace";
        ctx.fillText(`WP${i}`, p.sx + 5, p.sy - 5);
      }
      ctx.restore();
    }
  }

  if (vision && state.task?.task_id === 'vision-delivery') {
    if(document.getElementById('show-truth').checked && vision.truth) {
      ctx.save();ctx.globalAlpha=.25;ctx.strokeStyle='#cbd5e1';ctx.setLineDash([2,3]);
      for(const c of vision.truth.cubes) {if(c.state==='carried')continue;const p=worldToScreen(c.x,c.y);ctx.strokeRect(p.sx-8,p.sy-8,16,16);}
      for(const t of vision.truth.tags) {const p=worldToScreen(t.x,t.y);ctx.beginPath();ctx.arc(p.sx,p.sy,10,0,Math.PI*2);ctx.stroke();}
      ctx.restore();
    }
    for(const color of ['red','green','blue']) {
      const stock=vision.cubes.filter(c=>c.color===color && c.confirmed && c.state==='source');
      if(!stock.length)continue;
      const tl=worldToScreen(Math.min(...stock.map(c=>c.x))-4,Math.max(...stock.map(c=>c.y))+4);
      const br=worldToScreen(Math.max(...stock.map(c=>c.x))+4,Math.min(...stock.map(c=>c.y))-4);
      ctx.save();ctx.strokeStyle={red:'#ef4444',green:'#22c55e',blue:'#3b82f6'}[color];ctx.setLineDash([4,3]);
      ctx.strokeRect(tl.sx,tl.sy,br.sx-tl.sx,br.sy-tl.sy);ctx.fillStyle=ctx.strokeStyle;ctx.font='bold 11px sans-serif';
      ctx.fillText(`${color.toUpperCase()} SOURCE (${stock.length})`,tl.sx,tl.sy-6);ctx.restore();
    }
    for (const tag of vision.tags) {
      ctx.save();
      ctx.globalAlpha=tag.visible?1:.65;
      const z=tag.zone.map(p=>worldToScreen(p[0],p[1]));
      ctx.fillStyle='rgba(34,197,94,.16)';ctx.strokeStyle='#4ade80';ctx.lineWidth=2;
      ctx.beginPath();z.forEach((p,i)=>i?ctx.lineTo(p.sx,p.sy):ctx.moveTo(p.sx,p.sy));ctx.closePath();ctx.fill();ctx.stroke();
      const center={sx:z.reduce((a,p)=>a+p.sx,0)/4,sy:z.reduce((a,p)=>a+p.sy,0)/4};
      ctx.beginPath();ctx.arc(center.sx,center.sy,2.3*state.pxPerCm,0,2*Math.PI);ctx.stroke();
      ctx.fillStyle='#bbf7d0';ctx.font='10px sans-serif';ctx.fillText(`Person ${tag.id+1}`,center.sx+6,center.sy-9);
      const p=worldToScreen(tag.x,tag.y),size=12*state.pxPerCm;
      if(tagImages[tag.id].complete && tagImages[tag.id].naturalWidth>0)ctx.drawImage(tagImages[tag.id],p.sx-size/2,p.sy-size/2,size,size);
      ctx.fillStyle='#f1f5f9';ctx.font='bold 11px sans-serif';ctx.fillText(`Tag ${tag.id}`,p.sx-size/2,p.sy-size/2-5);
      ctx.restore();
    }
    for(const cube of vision.cubes) {
      const angle=state.theta*Math.PI/180;
      const carried=cube.state==='carried';
      const p=worldToScreen(carried?state.x+20*Math.cos(angle):cube.x,carried?state.y+20*Math.sin(angle):cube.y);
      ctx.save();ctx.translate(p.sx,p.sy);ctx.rotate(-(carried?state.theta:cube.yaw)*Math.PI/180);
      ctx.globalAlpha=cube.visible||carried?1:.5;
      ctx.fillStyle={red:'#ef4444',green:'#22c55e',blue:'#3b82f6'}[cube.color];
      const size=4.5*state.pxPerCm;if(cube.confirmed)ctx.fillRect(-size/2,-size/2,size,size);ctx.strokeStyle='white';ctx.strokeRect(-size/2,-size/2,size,size);ctx.restore();
    }
    const a=state.theta*Math.PI/180,f={x:Math.cos(a),y:Math.sin(a)},tip={x:state.x+20*f.x,y:state.y+20*f.y};
    const p=worldToScreen(state.x,state.y),g=worldToScreen(tip.x,tip.y);
    ctx.save();ctx.strokeStyle='#fef08a';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(p.sx,p.sy);ctx.lineTo(g.sx,g.sy);ctx.stroke();
    for(const sign of [-1,1]){const gap=state.arm.carrying?2.25:4;const j={x:tip.x-sign*gap*f.y,y:tip.y+sign*gap*f.x};
      const a=worldToScreen(j.x-3*f.x,j.y-3*f.y),b=worldToScreen(j.x+3*f.x,j.y+3*f.y);ctx.beginPath();ctx.moveTo(a.sx,a.sy);ctx.lineTo(b.sx,b.sy);ctx.stroke();}
    ctx.restore();
  }
  // 3. Breadcrumb trail
  if (state.trail.length > 1) {
    ctx.strokeStyle = "#38bdf8";
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    const p0 = worldToScreen(state.trail[0].x, state.trail[0].y);
    ctx.moveTo(p0.sx, p0.sy);
    for (let i = 1; i < state.trail.length; i++) {
      const p = worldToScreen(state.trail[i].x, state.trail[i].y);
      ctx.lineTo(p.sx, p.sy);
    }
    ctx.stroke();
  }

  // 4. Robot top-view sprite + heading arrow + non-arm Pickup/Drop/Carrying Mode rings
  const pos = worldToScreen(state.x, state.y);
  const rw = ROBOT_WIDTH_CM * state.pxPerCm;
  const rh = ROBOT_HEIGHT_CM * state.pxPerCm;
  const baseRadius = Math.max(rw, rh) * 0.54;
  const armMode = (state.arm && state.arm.mode) || "IDLE";
  const pulse = 0.5 + 0.5 * Math.sin(nowMs * 0.008);

  if (armMode === "PICKING") {
    ctx.save();
    ctx.strokeStyle = `rgba(245, 158, 11, ${0.45 + 0.5 * pulse})`;
    ctx.lineWidth = 3.5;
    ctx.beginPath();
    ctx.arc(pos.sx, pos.sy, baseRadius + 8 + pulse * 7, 0, Math.PI * 2);
    ctx.stroke();
    ctx.restore();
  } else if (armMode === "DROPPING") {
    ctx.save();
    ctx.strokeStyle = `rgba(34, 197, 94, ${0.45 + 0.5 * pulse})`;
    ctx.lineWidth = 3.5;
    ctx.beginPath();
    ctx.arc(pos.sx, pos.sy, baseRadius + 8 + pulse * 7, 0, Math.PI * 2);
    ctx.stroke();
    ctx.restore();
  } else if (armMode === "HOLDING") {
    ctx.save();
    ctx.strokeStyle = "rgba(168, 85, 247, 0.85)";
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.arc(pos.sx, pos.sy, baseRadius + 6, 0, Math.PI * 2);
    ctx.stroke();
    ctx.restore();
  } else if (armMode === "FAULT") {
    ctx.save();
    ctx.strokeStyle = `rgba(239, 68, 68, ${0.45 + 0.5 * pulse})`;
    ctx.lineWidth = 3.5;
    ctx.beginPath();
    ctx.arc(pos.sx, pos.sy, baseRadius + 7, 0, Math.PI * 2);
    ctx.stroke();
    ctx.restore();
  }

  const rotRad = -((state.theta - 90.0) * Math.PI) / 180.0;
  ctx.save();
  ctx.translate(pos.sx, pos.sy);
  ctx.rotate(rotRad);
  if (robotImgLoaded) {
    ctx.save();
    ctx.beginPath();
    ctx.arc(0, 0, Math.max(rw, rh) * 0.52, 0, Math.PI * 2);
    ctx.clip();
    ctx.drawImage(robotImg, -rw / 2, -rh / 2, rw, rh);
    ctx.restore();
  } else {
    ctx.fillStyle = "#1e293b";
    ctx.strokeStyle = "#e2e8f0";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(0, 0, rw / 2, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
  }
  const arrowLen = rh * 0.72;
  ctx.strokeStyle = "#22c55e";
  ctx.fillStyle = "#22c55e";
  ctx.lineWidth = 2.5;
  ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(0, -arrowLen); ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(0, -arrowLen - 7);
  ctx.lineTo(-5, -arrowLen + 3);
  ctx.lineTo(5, -arrowLen + 3);
  ctx.closePath();
  ctx.fill();

  // Cargo dot indicator on robot nose while holding/dropping
  if (armMode === "HOLDING" || armMode === "DROPPING") {
    ctx.fillStyle = "#f59e0b";
    ctx.strokeStyle = "#fef3c7";
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(0, -rh * 0.42, 5.5, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
  }
  ctx.restore();

  // Floating pill badge above robot for Pickup / Drop / Carrying / Fault mode
  if (armMode === "PICKING") {
    drawRoundedPill(pos.sx, pos.sy - baseRadius - 22, "▼ PICKUP MODE", "rgba(120, 53, 15, 0.92)", "#f59e0b", "#fde68a");
  } else if (armMode === "DROPPING") {
    drawRoundedPill(pos.sx, pos.sy - baseRadius - 22, "▲ DROP MODE", "rgba(20, 83, 45, 0.92)", "#22c55e", "#bbf7d0");
  } else if (armMode === "HOLDING") {
    drawRoundedPill(pos.sx, pos.sy - baseRadius - 22, "● CARRYING", "rgba(88, 28, 135, 0.9)", "#a855f7", "#f3e8ff");
  } else if (armMode === "FAULT") {
    drawRoundedPill(pos.sx, pos.sy - baseRadius - 22, "! ARM FAULT", "rgba(127, 29, 29, 0.92)", "#ef4444", "#fecaca");
  }

  // 5. Top-left HUD: Pose + Message Rate
  ctx.save();
  ctx.fillStyle = "rgba(15, 23, 42, 0.84)";
  ctx.strokeStyle = "#334155";
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.roundRect(12, 12, 260, 58, 8);
  ctx.fill();
  ctx.stroke();
  ctx.fillStyle = "#f1f5f9";
  ctx.font = "12px ui-monospace, SFMono-Regular, Menlo, monospace";
  ctx.fillText(`X:${state.x.toFixed(1)}  Y:${state.y.toFixed(1)}  Th:${state.theta.toFixed(1)}°`, 22, 33);
  ctx.fillStyle = "#38bdf8";
  ctx.fillText(`Rate: ${state.hz.toFixed(1)} Hz  |  Tx: ${state.lastTx}`, 22, 54);
  ctx.restore();

  // 6. Top-right Corner HUD: LTL Task Specification from JSON (auto-wrapped)
  if (state.task) {
    const boxW = Math.min(390, Math.max(290, w * 0.36));
    const bx = w - boxW - 12;
    const by = 12;
    ctx.save();
    ctx.font = "11px ui-monospace, SFMono-Regular, Menlo, monospace";
    const ltlLines = wrapLines(`LTL: ${state.task.ltl_formula}`, boxW - 24);
    const goal = (state.task.regions || []).find((r) => r.role === "goal");
    const isCover = (state.task.stages || []).some((s) => s.action === "pickup");
    const detailLine = isCover
      ? `Delivered: ${(state.arm && state.arm.delivered_count) || 0}/${(state.arm && state.arm.total_items) || 3} | Arm: ${armMode}`
      : (goal
          ? `Goal: X∈[${goal.bounds.x_min}, ${goal.bounds.x_max}], Y∈[${goal.bounds.y_min}, ${goal.bounds.y_max}] cm`
          : "");
    const boxH = 54 + ltlLines.length * 15 + (detailLine ? 18 : 0);

    const complete = (isCover && state.arm && state.arm.mission_complete) || (!isCover && state.goalReached);
    ctx.fillStyle = "rgba(15, 23, 42, 0.88)";
    ctx.strokeStyle = complete ? "#22c55e" : "#334155";
    ctx.lineWidth = complete ? 2 : 1;
    ctx.beginPath();
    ctx.roundRect(bx, by, boxW, boxH, 8);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = "#94a3b8";
    ctx.font = "bold 11px sans-serif";
    ctx.fillText(`TASK SPEC: ${state.task.name.toUpperCase()}`, bx + 12, by + 19);

    ctx.fillStyle = "#f8fafc";
    ctx.font = "11px ui-monospace, SFMono-Regular, Menlo, monospace";
    ltlLines.forEach((ln, idx) => {
      ctx.fillText(ln, bx + 12, by + 37 + idx * 15);
    });

    let curY = by + 37 + ltlLines.length * 15 + 3;
    if (detailLine) {
      ctx.fillStyle = "#cbd5e1";
      ctx.fillText(detailLine, bx + 12, curY);
      curY += 18;
    }

    const statusLabel = complete
      ? (isCover ? "MISSION COMPLETE ✓" : "GOAL REACHED ✓")
      : state.taskStatus;
    ctx.fillStyle = complete ? "#4ade80" : "#f59e0b";
    ctx.font = "bold 11px ui-monospace, SFMono-Regular, Menlo, monospace";
    ctx.fillText(`Status: ${statusLabel}`, bx + 12, curY);
    ctx.restore();
  }

  requestAnimationFrame(draw);
}
requestAnimationFrame(draw);

setInterval(() => {
  const now = performance.now();
  while (state.timestamps.length > 0 && now - state.timestamps[0] > 2000) {
    state.timestamps.shift();
  }
  state.hz = state.timestamps.length > 1
    ? ((state.timestamps.length - 1) * 1000) / (now - state.timestamps[0])
    : 0.0;
  document.getElementById("val-hz").textContent = `${state.hz.toFixed(1)} Hz`;
}, 250);

const dot = document.getElementById("status-dot");
const statusText = document.getElementById("status-text");
const logEl = document.getElementById("uart-log");

function appendLog(raw) {
  if (!raw) return;
  const lines = logEl.textContent === "Waiting for telemetry..."
    ? []
    : logEl.textContent.split("\n");
  lines.push(raw);
  if (lines.length > 30) lines.shift();
  logEl.textContent = lines.join("\n");
  logEl.scrollTop = logEl.scrollHeight;
}

const evtSource = new EventSource("/events");
evtSource.onopen = () => {
  dot.classList.add("live");
  statusText.textContent = "Live (10 Hz stream)";
};
evtSource.onerror = () => {
  dot.classList.remove("live");
  statusText.textContent = "Reconnecting...";
};
evtSource.onmessage = (e) => {
  const msg = JSON.parse(e.data);
  if (msg.type === "vision_state") {vision=msg;return;}
  if (msg.type === "status") {
    statusText.textContent = msg.text;
    return;
  }
  if (msg.type === "task_update") {
    state.task = msg.task;
    state.goalReached = false;
    if (msg.task && msg.task.task_id) {
      document.getElementById("sel-task").value = msg.task.task_id;
    }
    fitCameraToTask(msg.task);
    return;
  }
  if (msg.type === "task_status") {
    state.taskStatus = msg.status;
    if (msg.tx) {
      state.lastTx = msg.tx;
      document.getElementById("val-tx").textContent = msg.tx;
    }
    return;
  }
  if (msg.type === "arm_state") {
    state.arm = msg;
    updateArmUI();
    return;
  }
  if (msg.type === "uart_log") {
    appendLog(msg.raw);
    return;
  }

  state.x = msg.x;
  state.y = msg.y;
  state.theta = msg.theta;
  state.left = msg.left;
  state.right = msg.right;

  const last = state.trail[state.trail.length - 1];
  if (!last || Math.hypot(msg.x - last.x, msg.y - last.y) > 0.15) {
    state.trail.push({ x: msg.x, y: msg.y });
    if (state.trail.length > 5000) state.trail.shift();
  }

  const now = performance.now();
  state.timestamps.push(now);
  while (state.timestamps.length > 0 && now - state.timestamps[0] > 2000) {
    state.timestamps.shift();
  }
  state.hz = state.timestamps.length > 1
    ? ((state.timestamps.length - 1) * 1000) / (now - state.timestamps[0])
    : 0.0;
  state.msgCount += 1;

  document.getElementById("val-x").textContent = `${msg.x.toFixed(1)} cm`;
  document.getElementById("val-y").textContent = `${msg.y.toFixed(1)} cm`;
  document.getElementById("val-th").textContent = `${msg.theta.toFixed(1)}°`;
  document.getElementById("val-hz").textContent = `${state.hz.toFixed(1)} Hz`;
  document.getElementById("val-steps").textContent = `${msg.left} / ${msg.right}`;
  document.getElementById("val-cnt").textContent = state.msgCount;

  if (msg.raw) {
    appendLog(msg.raw);
  }
};
</script>
</body>
</html>
"""


class Broadcaster:
    def __init__(self):
        self._lock = threading.Lock()
        self._clients = []

    def subscribe(self):
        q = queue.Queue(maxsize=128)
        with self._lock:
            self._clients.append(q)
        return q

    def unsubscribe(self, q):
        with self._lock:
            if q in self._clients:
                self._clients.remove(q)

    def publish(self, payload_dict):
        data = json.dumps(payload_dict)
        with self._lock:
            for q in list(self._clients):
                try:
                    q.put_nowait(data)
                except queue.Full:
                    pass


BROADCASTER = Broadcaster()
SPRITE_PATH = DEFAULT_SPRITE
TASK_PATH = DEFAULT_TASK
SATEX_BIN = DEFAULT_SATEX_BIN
TASK_DATA = {}
ROBOT_SERVER = None
DEMO_MODE = False
DEMO_LOCK = threading.Lock()
POSE_LOCK = threading.Lock()
LATEST_POSE = {"x": 0.0, "y": 0.0, "theta": 90.0}
DEMO_CMD = "S"
DEMO_VISION_TWIST = None
VISION_MISSION = None
DEMO_ARM_CMD_QUEUE = queue.Queue()
DEMO_OVERRIDE_POSE = None
REACH_STOP_EVENT = threading.Event()
REACH_THREAD = None

ARM_STATE_LOCK = threading.Lock()
ARM_DONE_EVENT = threading.Event()
ARM_LAST_RESULT = None
ARM_STATE = {
    "mode": "IDLE",  # IDLE | PICKING | HOLDING | DROPPING | FAULT
    "carrying": False,
    "carried_from": None,
    "items": {},
    "delivered_count": 0,
    "total_items": 0,
    "mission_complete": False,
}


def get_arm_state_snapshot():
    with ARM_STATE_LOCK:
        snap = dict(ARM_STATE)
        snap["items"] = dict(ARM_STATE["items"])
        return snap


def reset_arm_state_for_task(task_data):
    stages = task_data.get("stages", [])
    items = {}
    for st in stages:
        if st.get("action") == "pickup":
            items[st["region"]] = "waiting"
    with ARM_STATE_LOCK:
        ARM_STATE["mode"] = "IDLE"
        ARM_STATE["carrying"] = False
        ARM_STATE["carried_from"] = None
        ARM_STATE["items"] = items
        ARM_STATE["delivered_count"] = 0
        ARM_STATE["total_items"] = len(items)
        ARM_STATE["mission_complete"] = False
        snap = dict(ARM_STATE)
        snap["items"] = dict(ARM_STATE["items"])
    BROADCASTER.publish({"type": "arm_state", **snap})
    return snap


def handle_uart_arm_line(line):
    """Parse RobotArm/Lab16_Tach_UART arm messages and broadcast state updates."""
    global ARM_LAST_RESULT
    clean = line.strip()
    if not clean:
        return
    BROADCASTER.publish({"type": "uart_log", "raw": clean})

    upper = clean.upper()
    changed = False
    done = False

    with ARM_STATE_LOCK:
        if "PICK START" in upper:
            ARM_STATE["mode"] = "PICKING"
            changed = True
        elif "PICK DONE" in upper:
            ARM_STATE["mode"] = "HOLDING"
            ARM_STATE["carrying"] = True
            ARM_LAST_RESULT = "PICK DONE"
            changed = True
            done = True
        elif "PLACE START" in upper:
            ARM_STATE["mode"] = "DROPPING"
            changed = True
        elif "PLACE DONE" in upper:
            ARM_STATE["mode"] = "IDLE"
            ARM_STATE["carrying"] = False
            ARM_LAST_RESULT = "PLACE DONE"
            changed = True
            done = True
        elif any(tok in upper for tok in ("PICK ABORTED", "PLACE ABORTED", "CYCLE ABORTED", "HOME ABORTED")):
            ARM_STATE["mode"] = "FAULT"
            ARM_LAST_RESULT = clean
            changed = True
            done = True
        elif upper.startswith("ERR:"):
            ARM_LAST_RESULT = clean
            done = True
        elif "STATE: IDLE" in upper:
            ARM_STATE["mode"] = "IDLE"
            ARM_STATE["carrying"] = False
            changed = True
        elif "STATE: HOLDING" in upper:
            ARM_STATE["mode"] = "HOLDING"
            ARM_STATE["carrying"] = True
            changed = True
        elif "STATE: FAULT" in upper:
            ARM_STATE["mode"] = "FAULT"
            changed = True
        elif "MANUAL RECOVERY ENABLED" in upper or "ARM HOME" in upper:
            ARM_STATE["mode"] = "IDLE"
            ARM_STATE["carrying"] = False
            ARM_STATE["carried_from"] = None
            changed = True

        snap = dict(ARM_STATE)
        snap["items"] = dict(ARM_STATE["items"])

    if changed:
        BROADCASTER.publish({"type": "arm_state", **snap})
    if done:
        ARM_DONE_EVENT.set()


def send_robot_cmd(cmd_char, status=None, publish_status=True):
    """Send one command through TCP, or to the built-in simulation in demo mode."""
    global DEMO_CMD, DEMO_VISION_TWIST
    cmd_char = cmd_char.upper()[:1]
    if DEMO_MODE:
        with DEMO_LOCK:
            DEMO_VISION_TWIST = None
            if cmd_char in ("P", "D", "C", "Q", "M", "H"):
                DEMO_CMD = "S"
                DEMO_ARM_CMD_QUEUE.put(cmd_char)
            else:
                DEMO_CMD = cmd_char
    elif ROBOT_SERVER is not None:
        ROBOT_SERVER.send_command(cmd_char)
    else:
        raise RuntimeError("Robot TCP server is not running")
    if publish_status:
        stat = status if status is not None else ("MANUAL" if REACH_STOP_EVENT.is_set() else "EXECUTING")
        BROADCASTER.publish({"type": "task_status", "status": stat, "tx": cmd_char})


def in_goal(x, y, task):
    for reg in task.get("regions", []):
        if reg.get("role") == "goal":
            b = reg["bounds"]
            return b["x_min"] <= x <= b["x_max"] and b["y_min"] <= y <= b["y_max"]
    return False


def goal_center(task):
    for reg in task.get("regions", []):
        if reg.get("role") == "goal":
            b = reg["bounds"]
            return (b["x_min"] + b["x_max"]) / 2.0, (b["y_min"] + b["y_max"]) / 2.0
    return 35.0, 35.0


def format_ltl(spec):
    op = spec.get("op", "")
    args = spec.get("args", [])
    if op == "atom":
        return f"({spec.get('robot', 'r1')} in {spec.get('region', 'goal')})"
    if op == "eventually" and args:
        return f"F {format_ltl(args[0])}"
    if op == "always" and args:
        return f"G {format_ltl(args[0])}"
    if op == "not" and args:
        return f"!{format_ltl(args[0])}"
    if op == "and" and args:
        return "(" + " & ".join(format_ltl(a) for a in args) + ")"
    if op == "or" and args:
        return "(" + " | ".join(format_ltl(a) for a in args) + ")"
    return json.dumps(spec)


def format_ltl_compact(spec):
    op = spec.get("op", "")
    args = spec.get("args", [])
    if op == "atom":
        return spec.get("region", "goal")
    if op == "eventually" and args:
        return f"F({format_ltl_compact(args[0])})"
    if op == "always" and args:
        return f"G({format_ltl_compact(args[0])})"
    if op == "not" and args:
        return f"!{format_ltl_compact(args[0])}"
    if op == "and" and args:
        return " & ".join(format_ltl_compact(a) for a in args)
    if op == "or" and args:
        return "(" + " | ".join(format_ltl_compact(a) for a in args) + ")"
    return json.dumps(spec)


def extract_mission_stages(spec):
    """Extract ordered pickup/drop/goal stages from nested F/and/atom LTL specs."""
    stages = []
    drop_counter = 0

    def walk(node):
        nonlocal drop_counter
        op = node.get("op", "")
        args = node.get("args", [])
        if op == "eventually" and args:
            walk(args[0])
        elif op == "and" and args:
            for a in args:
                walk(a)
        elif op == "atom":
            reg = node.get("region", "")
            if reg.startswith("place") or reg.startswith("pick"):
                suffix = reg[5:] if reg.startswith("place") else reg[4:]
                label = f"Pick Place {suffix}" if suffix else f"Pick {reg}"
                stages.append({"region": reg, "action": "pickup", "label": label})
            elif reg == "home":
                drop_counter += 1
                stages.append({"region": "home", "action": "drop", "label": f"Drop #{drop_counter} at Home"})
            elif reg == "goal":
                stages.append({"region": "goal", "action": "goal", "label": "Goal"})

    walk(spec)
    return stages


def halfspace_to_bounds(A, b):
    """Extract axis-aligned 2D bounding box from SatEX halfspaces A @ [x, y] <= b."""
    x_min, x_max, y_min, y_max = -100.0, 100.0, -100.0, 100.0
    for row, rhs in zip(A, b):
        ax, ay = float(row[0]), float(row[1])
        rhs = float(rhs)
        if abs(ay) < 1e-9 and abs(ax) > 1e-9:
            if ax > 0:
                x_max = min(x_max, rhs / ax)
            else:
                x_min = max(x_min, rhs / ax)
        elif abs(ax) < 1e-9 and abs(ay) > 1e-9:
            if ay > 0:
                y_max = min(y_max, rhs / ay)
            else:
                y_min = max(y_min, rhs / ay)
    return {"x_min": x_min, "x_max": x_max, "y_min": y_min, "y_max": y_max}


def task_id_from_path(task_path):
    base = os.path.basename(task_path)
    if base == os.path.basename(COVER_PICK_PLACE_TASK):
        return "cover-pick-place"
    if base == os.path.basename(REACH_AVOID_TASK):
        return "reach-avoid"
    return "reach"


def load_and_solve_task(task_path, satex_bin, start_xy=None):
    """Load a SatEX Problem JSON and run SatEX to synthesize waypoints from start_xy."""
    with open(task_path, "r", encoding="utf-8") as f:
        problem = json.load(f)

    robot = problem["robots"][0]
    robot_name = robot["name"]
    pos_idx = robot["dynamics"].get("position_indices", [0, 1])

    if start_xy is not None:
        init_state = list(robot["initial_state"])
        init_state[pos_idx[0]] = float(start_xy[0])
        init_state[pos_idx[1]] = float(start_xy[1])
        robot["initial_state"] = init_state

    regions = []
    region_centers = {}
    for reg in problem.get("workspace", {}).get("regions", []):
        name = reg["name"]
        if name == "goal":
            role = "goal"
        elif name == "start":
            role = "start"
        elif name == "home":
            role = "home"
        elif name.startswith("place") or name.startswith("pick"):
            role = "pickup"
        else:
            role = "arena"
        bounds = halfspace_to_bounds(reg["A"], reg["b"])
        regions.append({
            "name": name,
            "role": role,
            "bounds": bounds,
        })
        region_centers[name] = (
            (bounds["x_min"] + bounds["x_max"]) / 2.0,
            (bounds["y_min"] + bounds["y_max"]) / 2.0,
        )

    obstacles = []
    for obs in problem.get("workspace", {}).get("obstacles", []):
        obstacles.append({
            "name": obs["name"],
            "bounds": halfspace_to_bounds(obs["A"], obs["b"]),
        })

    spec = problem.get("specification", {})
    pickup_regions = [r["name"] for r in regions if r["role"] == "pickup"]
    has_home = any(r["role"] == "home" for r in regions)
    is_cover = bool(pickup_regions and has_home)

    if is_cover:
        ltl_str = " & ".join(f"F({p} & F(home))" for p in pickup_regions) + " & G(p_i -> !p_j U home)"
    else:
        ltl_str = format_ltl(spec)
    if obstacles:
        ltl_str = f"{ltl_str} & G !({robot_name} in {obstacles[0]['name']})"

    if not os.path.exists(satex_bin):
        raise FileNotFoundError(f"SatEX binary not found at {satex_bin}")

    with tempfile.TemporaryDirectory(prefix="satex_hitl_") as tmpdir:
        solved_problem_path = os.path.join(tmpdir, "problem.json")
        with open(solved_problem_path, "w", encoding="utf-8") as pf:
            json.dump(problem, pf)

        cmd = [
            satex_bin, "solve", solved_problem_path,
            "--min-horizon", "1",
            "--max-horizon", "25",
            "--output", tmpdir,
        ]
        subprocess.run(cmd, capture_output=True, text=True, check=True)
        result_path = os.path.join(tmpdir, "result.json")
        with open(result_path, "r", encoding="utf-8") as rf:
            result = json.load(rf)

    if result.get("status") != "sat":
        raise RuntimeError(f"SatEX failed to find a plan: status={result.get('status')}")

    raw_states = result["states"][robot_name]
    raw_regions = result.get("regions", {}).get(robot_name, [])

    if is_cover and raw_regions:
        # Derive pickup/drop sequence dynamically in whatever order SatEX chose
        remaining_pickups = set(pickup_regions)
        carrying = None
        drop_num = 0
        stages = []
        plan_steps = [{
            "x": float(raw_states[0][pos_idx[0]]),
            "y": float(raw_states[0][pos_idx[1]]),
            "region": raw_regions[0],
            "action": "transit",
            "stage_idx": -1,
            "label": "Start",
        }]
        for t in range(len(raw_states)):
            px = float(raw_states[t][pos_idx[0]])
            py = float(raw_states[t][pos_idx[1]])
            reg = raw_regions[t]
            if carrying is None and reg in remaining_pickups:
                remaining_pickups.remove(reg)
                carrying = reg
                suffix = reg[5:] if reg.startswith("place") else reg[4:]
                label = f"Pick Place {suffix}" if suffix else f"Pick {reg}"
                stage_idx = len(stages)
                stages.append({"region": reg, "action": "pickup", "label": label})
                cx, cy = region_centers[reg]
                if obstacles and math.hypot(px - cx, py - cy) > 2.0:
                    prev = plan_steps[-1]
                    if math.hypot(px - prev["x"], py - prev["y"]) > 1.5:
                        plan_steps.append({
                            "x": px,
                            "y": py,
                            "region": reg,
                            "action": "transit",
                            "stage_idx": stage_idx,
                            "label": f"Enter {reg}",
                        })
                plan_steps.append({
                    "x": cx,
                    "y": cy,
                    "region": reg,
                    "action": "pickup",
                    "stage_idx": stage_idx,
                    "label": label,
                })
            elif carrying is not None and reg == "home":
                drop_num += 1
                label = f"Drop #{drop_num} at Home ({carrying.upper()})"
                stage_idx = len(stages)
                stages.append({"region": "home", "action": "drop", "label": label})
                carrying = None
                cx, cy = region_centers["home"]
                if obstacles and math.hypot(px - cx, py - cy) > 2.0:
                    prev = plan_steps[-1]
                    if math.hypot(px - prev["x"], py - prev["y"]) > 1.5:
                        plan_steps.append({
                            "x": px,
                            "y": py,
                            "region": reg,
                            "action": "transit",
                            "stage_idx": stage_idx,
                            "label": "Enter home",
                        })
                plan_steps.append({
                    "x": cx,
                    "y": cy,
                    "region": "home",
                    "action": "drop",
                    "stage_idx": stage_idx,
                    "label": label,
                })
            elif t > 0:
                prev = plan_steps[-1]
                if math.hypot(px - prev["x"], py - prev["y"]) > 1.5:
                    plan_steps.append({
                        "x": px,
                        "y": py,
                        "region": reg,
                        "action": "transit",
                        "stage_idx": len(stages),
                        "label": f"Transit ({reg})",
                    })
        if remaining_pickups or carrying is not None:
            raise RuntimeError(
                f"Incomplete cover trace: remaining={sorted(remaining_pickups)}, carrying={carrying}"
            )
        waypoints = [[s["x"], s["y"]] for s in plan_steps]
    else:
        stages = extract_mission_stages(spec)
        waypoints = [[float(s[pos_idx[0]]), float(s[pos_idx[1]])] for s in raw_states]
        plan_steps = [
            {
                "x": wp[0],
                "y": wp[1],
                "region": raw_regions[i] if i < len(raw_regions) else "arena",
                "action": "goal" if i == len(waypoints) - 1 else "transit",
                "stage_idx": 0 if i == len(waypoints) - 1 else -1,
                "label": f"WP {i}",
            }
            for i, wp in enumerate(waypoints)
        ]

    print(
        f"SatEX solved '{problem.get('name', 'task')}' from {robot['initial_state']} "
        f"in horizon={result.get('horizon')} ({result.get('stats', {}).get('search_elapsed', 0):.3f}s) "
        f"-> waypoints: {waypoints}"
    )

    return {
        "task_id": task_id_from_path(task_path),
        "name": problem.get("name", "Simple Reach"),
        "ltl_formula": ltl_str,
        "specification": spec,
        "regions": regions,
        "obstacles": obstacles,
        "stages": stages,
        "plan_steps": plan_steps,
        "waypoints": waypoints,
        "solver_horizon": result.get("horizon"),
    }


def _sleep_interruptible(seconds):
    deadline = time.monotonic() + seconds
    while not REACH_STOP_EVENT.is_set():
        rem = deadline - time.monotonic()
        if rem <= 0:
            return True
        time.sleep(min(0.05, rem))
    return False


def _execute_arm_action(cmd_char, expected_result, status_label, timeout_s=12.0):
    global ARM_LAST_RESULT
    send_robot_cmd("S", status=status_label, publish_status=False)
    if not _sleep_interruptible(0.2):
        return False, "STOPPED"

    ARM_DONE_EVENT.clear()
    with ARM_STATE_LOCK:
        ARM_LAST_RESULT = None

    BROADCASTER.publish({"type": "task_status", "status": status_label, "tx": cmd_char})
    send_robot_cmd(cmd_char, publish_status=False)

    deadline = time.monotonic() + timeout_s
    while not REACH_STOP_EVENT.is_set():
        if ARM_DONE_EVENT.wait(timeout=0.1):
            break
        if time.monotonic() >= deadline:
            return False, "TIMEOUT"

    if REACH_STOP_EVENT.is_set():
        return False, "STOPPED"

    with ARM_STATE_LOCK:
        res = ARM_LAST_RESULT
    if res == expected_result:
        return True, res
    return False, res or "UNKNOWN"


class PIDController:
    """Discrete-time PID controller with integral anti-windup and output clamping."""

    def __init__(self, kp, ki, kd, output_limit=1.0, integral_limit=None):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.output_limit = float(output_limit)
        self.integral_limit = (
            float(integral_limit) if integral_limit is not None else float(output_limit)
        )
        self.integral = 0.0
        self.prev_error = None

    def reset(self):
        self.integral = 0.0
        self.prev_error = None

    def update(self, error, dt):
        dt = max(1e-3, min(0.5, float(dt)))
        deriv = 0.0 if self.prev_error is None else (error - self.prev_error) / dt
        self.prev_error = error
        self.integral = max(
            -self.integral_limit,
            min(self.integral_limit, self.integral + error * dt),
        )
        out = self.kp * error + self.ki * self.integral + self.kd * deriv
        return max(-self.output_limit, min(self.output_limit, out))


class WaypointPIDController:
    """Dual-loop (heading + distance) PID controller outputting time-proportional F/L/R/S."""

    CONTROL_PERIOD_S = 0.1
    HEADING_DEADBAND_DEG = 4.0
    MIN_PULSE_FRAC = 0.20
    FULL_DUTY_FRAC = 0.90

    def __init__(
        self,
        kp_ang=0.035,
        ki_ang=0.004,
        kd_ang=0.004,
        kp_lin=0.060,
        ki_lin=0.008,
        kd_lin=0.008,
    ):
        self.angular_pid = PIDController(
            kp=kp_ang, ki=ki_ang, kd=kd_ang, output_limit=1.0, integral_limit=30.0
        )
        self.linear_pid = PIDController(
            kp=kp_lin, ki=ki_lin, kd=kd_lin, output_limit=1.0, integral_limit=25.0
        )

    def reset(self):
        self.angular_pid.reset()
        self.linear_pid.reset()

    def compute(self, x, y, theta_deg, target_x, target_y, dt, transit=False):
        dx = target_x - x
        dy = target_y - y
        dist = math.hypot(dx, dy)
        target_deg = math.degrees(math.atan2(dy, dx))
        err_deg = (target_deg - theta_deg + 180.0) % 360.0 - 180.0

        u_ang = self.angular_pid.update(err_deg, dt)
        if abs(err_deg) > self.HEADING_DEADBAND_DEG:
            self.linear_pid.reset()
            cmd = "L" if u_ang >= 0.0 else "R"
            duty = min(1.0, max(self.MIN_PULSE_FRAC, abs(u_ang)))
            return cmd, duty, dist, err_deg

        eff_dist = max(dist, 18.0) if transit else dist
        u_lin = self.linear_pid.update(eff_dist, dt)
        duty = min(1.0, max(self.MIN_PULSE_FRAC, u_lin))
        return "F", duty, dist, err_deg


def _apply_pid_pulse(cmd, duty, status_label, period_s=WaypointPIDController.CONTROL_PERIOD_S):
    """Modulate single-char F/L/R/S UART commands by PID duty cycle over one control period."""
    pct = int(round(duty * 100.0))
    tx_label = f"{cmd} {pct}%"
    if duty <= 0.05 or cmd == "S":
        send_robot_cmd("S", publish_status=False)
        BROADCASTER.publish({"type": "task_status", "status": status_label, "tx": "S"})
        _sleep_interruptible(period_s)
        return

    send_robot_cmd(cmd, publish_status=False)
    BROADCASTER.publish({"type": "task_status", "status": status_label, "tx": tx_label})

    if duty >= WaypointPIDController.FULL_DUTY_FRAC:
        _sleep_interruptible(period_s)
        return

    on_time = max(0.02, min(period_s - 0.02, duty * period_s))
    off_time = period_s - on_time
    if not _sleep_interruptible(on_time):
        return
    send_robot_cmd("S", publish_status=False)
    _sleep_interruptible(off_time)


def _run_single_goal_loop(task_data, start_x, start_y):
    waypoints = task_data.get("waypoints", [[start_x, start_y]])
    gx, gy = goal_center(task_data)
    pid = WaypointPIDController()
    last_t = time.monotonic()

    wp_idx = 1 if len(waypoints) > 1 else 0
    while not REACH_STOP_EVENT.is_set():
        with POSE_LOCK:
            x = LATEST_POSE["x"]
            y = LATEST_POSE["y"]
            th = LATEST_POSE["theta"]

        if in_goal(x, y, task_data):
            send_robot_cmd("S", publish_status=False)
            BROADCASTER.publish({"type": "task_status", "status": "GOAL REACHED ✓", "tx": "S"})
            return

        if wp_idx < len(waypoints):
            wx, wy = waypoints[wp_idx]
            is_transit = wp_idx < len(waypoints) - 1
        else:
            wx, wy = gx, gy
            is_transit = False

        dx = wx - x
        dy = wy - y
        dist = math.hypot(dx, dy)
        tol = 3.0 if is_transit else 2.0

        if dist < tol:
            if wp_idx < len(waypoints):
                wp_idx += 1
                pid.reset()
                continue
            else:
                send_robot_cmd("S", publish_status=False)
                BROADCASTER.publish({"type": "task_status", "status": "GOAL REACHED ✓", "tx": "S"})
                return

        now = time.monotonic()
        dt = now - last_t
        last_t = now

        cmd, duty, _, _ = pid.compute(x, y, th, wx, wy, dt, transit=is_transit)
        step_label = f"WP {min(wp_idx, len(waypoints) - 1)}/{max(1, len(waypoints) - 1)}"
        _apply_pid_pulse(cmd, duty, f"PID ({step_label})")

    send_robot_cmd("S", publish_status=False)
    BROADCASTER.publish({"type": "task_status", "status": "STOPPED", "tx": "S"})


def _run_cover_pick_place_loop(task_data):
    reset_arm_state_for_task(task_data)
    plan_steps = task_data.get("plan_steps", [])
    step_idx = 1 if len(plan_steps) > 1 else 0
    pid = WaypointPIDController()
    last_t = time.monotonic()

    while not REACH_STOP_EVENT.is_set() and step_idx < len(plan_steps):
        step = plan_steps[step_idx]
        with POSE_LOCK:
            x = LATEST_POSE["x"]
            y = LATEST_POSE["y"]
            th = LATEST_POSE["theta"]

        dx = step["x"] - x
        dy = step["y"] - y
        dist = math.hypot(dx, dy)
        action = step.get("action", "transit")
        tol = 3.0 if action == "transit" else 2.0

        if dist < tol:
            if action == "transit":
                step_idx += 1
                pid.reset()
                continue

            if action == "pickup":
                reg = step["region"]
                ok, res = _execute_arm_action("P", "PICK DONE", f"PICKUP MODE — {reg.upper()}")
                if not ok:
                    send_robot_cmd("S", publish_status=False)
                    if res != "STOPPED":
                        BROADCASTER.publish({"type": "task_status", "status": f"ARM ERR: {res}", "tx": "S"})
                    else:
                        BROADCASTER.publish({"type": "task_status", "status": "STOPPED", "tx": "S"})
                    return
                with ARM_STATE_LOCK:
                    ARM_STATE["items"][reg] = "picked"
                    ARM_STATE["carried_from"] = reg
                    snap = dict(ARM_STATE)
                    snap["items"] = dict(ARM_STATE["items"])
                BROADCASTER.publish({"type": "arm_state", **snap})
                step_idx += 1
                pid.reset()
                last_t = time.monotonic()
                continue

            if action == "drop":
                with ARM_STATE_LOCK:
                    deliv_num = ARM_STATE["delivered_count"] + 1
                    total = max(1, ARM_STATE["total_items"])
                ok, res = _execute_arm_action("D", "PLACE DONE", f"DROP MODE — HOME (#{deliv_num}/{total})")
                if not ok:
                    send_robot_cmd("S", publish_status=False)
                    if res != "STOPPED":
                        BROADCASTER.publish({"type": "task_status", "status": f"ARM ERR: {res}", "tx": "S"})
                    else:
                        BROADCASTER.publish({"type": "task_status", "status": "STOPPED", "tx": "S"})
                    return
                with ARM_STATE_LOCK:
                    src = ARM_STATE["carried_from"]
                    if src and src in ARM_STATE["items"]:
                        ARM_STATE["items"][src] = "delivered"
                    ARM_STATE["carried_from"] = None
                    ARM_STATE["delivered_count"] += 1
                    snap = dict(ARM_STATE)
                    snap["items"] = dict(ARM_STATE["items"])
                BROADCASTER.publish({"type": "arm_state", **snap})
                step_idx += 1
                pid.reset()
                last_t = time.monotonic()
                continue

            step_idx += 1
            pid.reset()
            continue

        now = time.monotonic()
        dt = now - last_t
        last_t = now

        cmd, duty, _, _ = pid.compute(
            x, y, th, step["x"], step["y"], dt, transit=(action == "transit")
        )
        label = step.get("label", f"Step {step_idx}")
        _apply_pid_pulse(cmd, duty, f"PID → {label}")

    send_robot_cmd("S", publish_status=False)
    if REACH_STOP_EVENT.is_set():
        BROADCASTER.publish({"type": "task_status", "status": "STOPPED", "tx": "S"})
        return

    with ARM_STATE_LOCK:
        ARM_STATE["mission_complete"] = True
        delivered = ARM_STATE["delivered_count"]
        total = ARM_STATE["total_items"]
        snap = dict(ARM_STATE)
        snap["items"] = dict(ARM_STATE["items"])
    BROADCASTER.publish({
        "type": "task_status",
        "status": f"MISSION COMPLETE ✓ ({delivered}/{total} DELIVERED)",
        "tx": "S",
    })
    BROADCASTER.publish({"type": "arm_state", **snap})


def reach_controller_loop():
    """Plan from current (X, Y) using SatEX and execute reach or cover pick-and-place."""
    global TASK_DATA
    if TASK_DATA.get("task_id") == "vision-delivery" and VISION_MISSION is not None:
        try:
            VISION_MISSION.run()
        except (RuntimeError, ValueError, OSError, subprocess.SubprocessError) as exc:
            send_robot_cmd("S", publish_status=False)
            VISION_MISSION.status(f"VISION STOP: {exc}")
        return
    with POSE_LOCK:
        start_x = LATEST_POSE["x"]
        start_y = LATEST_POSE["y"]

    BROADCASTER.publish({"type": "task_status", "status": "PLANNING (SatEX)...", "tx": "—"})
    try:
        if os.path.exists(TASK_PATH):
            TASK_DATA = load_and_solve_task(TASK_PATH, SATEX_BIN, start_xy=(start_x, start_y))
            BROADCASTER.publish({"type": "task_update", "task": TASK_DATA})
    except Exception as exc:
        BROADCASTER.publish({"type": "task_status", "status": f"PLAN ERR: {exc}", "tx": "S"})
        send_robot_cmd("S", publish_status=False)
        return

    try:
        is_cover = any(s.get("action") in ("pickup", "drop") for s in TASK_DATA.get("stages", []))
        if is_cover:
            _run_cover_pick_place_loop(TASK_DATA)
        else:
            _run_single_goal_loop(TASK_DATA, start_x, start_y)
    except (OSError, RuntimeError) as exc:
        REACH_STOP_EVENT.set()
        BROADCASTER.publish({"type": "task_status", "status": f"TCP ERR: {exc}", "tx": "S"})


def start_reach_task():
    global REACH_THREAD
    stop_reach_task()
    if REACH_THREAD is not None and REACH_THREAD.is_alive():
        BROADCASTER.publish({"type":"task_status", "status":"STOPPING: wait for the current planner to finish", "tx":"S"})
        return
    REACH_STOP_EVENT.clear()
    REACH_THREAD = threading.Thread(target=reach_controller_loop, daemon=True)
    REACH_THREAD.start()


def stop_reach_task():
    global REACH_THREAD
    REACH_STOP_EVENT.set()
    if REACH_THREAD is not None and REACH_THREAD.is_alive():
        REACH_THREAD.join(timeout=0.5)
    send_robot_cmd("S")


class HitlHandler(http.server.BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        pass

    def do_GET(self):
        if self.path.startswith("/vision.jpg") and VISION_MISSION is not None:
            VISION_MISSION.observe(update_map=False)
            body = VISION_MISSION.jpeg
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers(); self.wfile.write(body)
        elif self.path == "/vision-map" and VISION_MISSION is not None:
            body = json.dumps(VISION_MISSION.memory.snapshot(), indent=2).encode()
            self.send_response(200); self.send_header("Content-Type", "application/json")
            self.send_header("Content-Disposition", 'attachment; filename="remembered-map.json"')
            self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body)
        elif self.path == "/vision-state" and VISION_MISSION is not None:
            body = json.dumps(VISION_MISSION.snapshot()).encode()
            self.send_response(200); self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body)
        elif re.fullmatch(r"/tag/[0-3]\.png", self.path):
            import cv2
            marker = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), int(self.path[5]), 120)
            marker = cv2.copyMakeBorder(marker,12,12,12,12,cv2.BORDER_CONSTANT,value=255)
            body = cv2.imencode('.png', marker)[1].tobytes()
            self.send_response(200); self.send_header("Content-Type", "image/png")
            self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body)
        elif self.path in ("/", "/index.html"):
            body = HTML_PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/task":
            body = json.dumps(TASK_DATA).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/state":
            payload = {"task": TASK_DATA, "arm_state": get_arm_state_snapshot()}
            body = json.dumps(payload).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/robot.png":
            path = SPRITE_PATH if os.path.exists(SPRITE_PATH) else FALLBACK_SPRITE
            if not os.path.exists(path):
                self.send_error(404, "Robot sprite not found")
                return
            with open(path, "rb") as f:
                data = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "image/png")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        elif self.path == "/events":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            q = BROADCASTER.subscribe()
            try:
                init_arm = json.dumps({"type": "arm_state", **get_arm_state_snapshot()})
                self.wfile.write(f"data: {init_arm}\n\n".encode("utf-8"))
                self.wfile.flush()
                while True:
                    msg = q.get()
                    self.wfile.write(f"data: {msg}\n\n".encode("utf-8"))
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                BROADCASTER.unsubscribe(q)
        else:
            self.send_error(404)

    def do_POST(self):
        try:
            self._do_POST()
        except (OSError, RuntimeError, ValueError) as exc:
            body = json.dumps({"ok": False, "error": str(exc)}).encode("utf-8")
            self.send_response(503)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    def _do_POST(self):
        global TASK_PATH, TASK_DATA
        if self.path == "/control":
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            try:
                body = json.loads(raw.decode("utf-8"))
            except json.JSONDecodeError:
                self.send_error(400, "Invalid JSON")
                return

            action = body.get("action")
            cmd = body.get("cmd")
            if action == "select_task" and body.get("task") == "vision-delivery":
                global VISION_MISSION
                if not DEMO_MODE:
                    self.send_error(409, "Vision fixture requires --demo; no hardware calibration is loaded")
                    return
                stop_reach_task()
                if REACH_THREAD is not None and REACH_THREAD.is_alive():
                    self.send_error(409, "Current planner is stopping; retry task selection shortly")
                    return
                from hitl_vision import VisionMission
                VISION_MISSION = VisionMission(sys.modules[__name__])
                TASK_DATA.clear(); TASK_DATA.update(VISION_MISSION.task())
                reset_arm_state_for_task(TASK_DATA)
                BROADCASTER.publish({"type":"task_update", "task":TASK_DATA})
                BROADCASTER.publish(VISION_MISSION.snapshot())
            elif action == "select_task":
                stop_reach_task()
                if REACH_THREAD is not None and REACH_THREAD.is_alive():
                    self.send_error(409, "Current planner is stopping; retry task selection shortly")
                    return
                choice = body.get("task", "cover-pick-place")
                if choice == "cover-pick-place":
                    TASK_PATH = COVER_PICK_PLACE_TASK
                elif choice == "reach-avoid":
                    TASK_PATH = REACH_AVOID_TASK
                else:
                    TASK_PATH = REACH_TASK
                with POSE_LOCK:
                    sx, sy = LATEST_POSE["x"], LATEST_POSE["y"]
                if os.path.exists(TASK_PATH):
                    TASK_DATA = load_and_solve_task(TASK_PATH, SATEX_BIN, start_xy=(sx, sy))
                    reset_arm_state_for_task(TASK_DATA)
                    BROADCASTER.publish({"type": "task_update", "task": TASK_DATA})
                    BROADCASTER.publish({"type": "task_status", "status": "READY", "tx": "S"})
            elif action == "run_reach":
                start_reach_task()
            elif action == "stop_reach":
                stop_reach_task()
            elif action == "set_pose":
                global DEMO_OVERRIDE_POSE
                with DEMO_LOCK:
                    DEMO_OVERRIDE_POSE = (
                        float(body.get("x", 0.0)),
                        float(body.get("y", 0.0)),
                        float(body.get("theta", 90.0)),
                    )
                with POSE_LOCK:
                    LATEST_POSE["x"] = DEMO_OVERRIDE_POSE[0]
                    LATEST_POSE["y"] = DEMO_OVERRIDE_POSE[1]
                    LATEST_POSE["theta"] = DEMO_OVERRIDE_POSE[2]
            elif cmd:
                if TASK_DATA.get('task_id') == 'vision-delivery' and str(cmd).upper()[:1] in ('P','D','C'):
                    self.send_error(409, 'Camera mode requires source inventory and visual alignment; use Run LTL Task')
                    return
                REACH_STOP_EVENT.set()
                send_robot_cmd(str(cmd))

            resp = b'{"ok":true}'
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(resp)))
            self.end_headers()
            self.wfile.write(resp)
        else:
            self.send_error(404)


class ThreadingHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def handle_telemetry_line(line):
    """Apply one newline-delimited UART line received from the Pi TCP client."""
    line = line.strip()
    m = ODOM_RE.search(line)
    if m:
        x = float(m.group(1))
        y = float(m.group(2))
        th = float(m.group(3))
        with POSE_LOCK:
            LATEST_POSE["x"] = x
            LATEST_POSE["y"] = y
            LATEST_POSE["theta"] = th
        BROADCASTER.publish({
            "type": "pose",
            "x": x,
            "y": y,
            "theta": th,
            "left": int(m.group(4)) if m.group(4) else 0,
            "right": int(m.group(5)) if m.group(5) else 0,
            "raw": line,
        })
    elif line:
        handle_uart_arm_line(line)


class RobotTCPServer:
    """Laptop command/telemetry servers for two independent Pi client sockets."""

    VALID_COMMANDS = frozenset("FBLRSZPDCQMH")

    def __init__(self, host, command_port, telemetry_port, on_telemetry, on_status):
        self.host = host
        self.command_port = command_port
        self.telemetry_port = telemetry_port
        self.on_telemetry = on_telemetry
        self.on_status = on_status
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._command_client = None
        self._telemetry_client = None
        self._command_peer = None
        self._telemetry_peer = None
        self._command_listener = None
        self._telemetry_listener = None
        self._threads = []

    @staticmethod
    def _listener(host, port):
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind((host, port))
        listener.listen(1)
        listener.settimeout(0.5)
        return listener

    def start(self):
        self._command_listener = self._listener(self.host, self.command_port)
        try:
            self._telemetry_listener = self._listener(self.host, self.telemetry_port)
        except Exception:
            self._command_listener.close()
            raise
        self.command_port = self._command_listener.getsockname()[1]
        self.telemetry_port = self._telemetry_listener.getsockname()[1]
        for target, listener in (
            (self._command_loop, self._command_listener),
            (self._telemetry_loop, self._telemetry_listener),
        ):
            thread = threading.Thread(target=target, args=(listener,), daemon=True)
            thread.start()
            self._threads.append(thread)
        self._publish_status()
        return self

    def _publish_status(self):
        command = self._command_peer or "waiting"
        telemetry = self._telemetry_peer or "waiting"
        self.on_status(
            f"TCP {self.host}:{self.command_port}/{self.telemetry_port} — "
            f"commands: {command}; telemetry: {telemetry}"
        )

    @staticmethod
    def _peer(address):
        return f"{address[0]}:{address[1]}"

    @staticmethod
    def _close(sock):
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass

    def send_command(self, command):
        command = str(command).upper()[:1]
        if command not in self.VALID_COMMANDS:
            raise ValueError(f"Unsupported robot command: {command!r}")
        with self._lock:
            client = self._command_client
            if client is None:
                raise RuntimeError("Raspberry Pi command client is not connected")
            try:
                # The firmware protocol uses raw characters, not newline commands.
                client.sendall(command.encode("ascii"))
            except OSError:
                if self._command_client is client:
                    self._command_client = None
                    self._command_peer = None
                self._close(client)
                self._publish_status()
                raise

    def _command_loop(self, listener):
        while not self._stop.is_set():
            try:
                client, address = listener.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            client.settimeout(0.5)
            with self._lock:
                self._command_client = client
                self._command_peer = self._peer(address)
            self._publish_status()
            try:
                while not self._stop.is_set():
                    try:
                        data = client.recv(1024)
                    except socket.timeout:
                        continue
                    if not data:
                        break
                    # This connection is laptop -> Pi only; telemetry uses the other port.
            except OSError:
                pass
            finally:
                with self._lock:
                    if self._command_client is client:
                        self._command_client = None
                        self._command_peer = None
                self._close(client)
                self._publish_status()

    def _telemetry_loop(self, listener):
        while not self._stop.is_set():
            try:
                client, address = listener.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            client.settimeout(0.5)
            with self._lock:
                self._telemetry_client = client
                self._telemetry_peer = self._peer(address)
            self._publish_status()
            buffer = b""
            try:
                while not self._stop.is_set():
                    try:
                        chunk = client.recv(4096)
                    except socket.timeout:
                        continue
                    if not chunk:
                        break
                    buffer += chunk
                    if len(buffer) > 65536:
                        raise ValueError("Telemetry line exceeded 64 KiB")
                    while True:
                        endings = [
                            index for index in (buffer.find(b"\r"), buffer.find(b"\n"))
                            if index >= 0
                        ]
                        if not endings:
                            break
                        index = min(endings)
                        raw, buffer = buffer[:index], buffer[index + 1:]
                        line = raw.decode("ascii", errors="replace").strip()
                        if line:
                            self.on_telemetry(line)
            except (OSError, ValueError):
                pass
            finally:
                with self._lock:
                    if self._telemetry_client is client:
                        self._telemetry_client = None
                        self._telemetry_peer = None
                self._close(client)
                self._publish_status()

    def close(self):
        self._stop.set()
        for sock in (
            self._command_listener, self._telemetry_listener,
            self._command_client, self._telemetry_client,
        ):
            self._close(sock)
        for thread in self._threads:
            thread.join(timeout=1.0)


def demo_loop():
    """Simulates Lab16_Tach_UART drive (50 Hz physics, 10 Hz odometry) + RobotArm UART."""
    global DEMO_CMD, DEMO_OVERRIDE_POSE
    BROADCASTER.publish({"type": "status", "text": "Demo Mode (10 Hz Drive + Arm)"})
    x, y, th = 0.0, 0.0, 90.0
    steps_l_f, steps_r_f = 0.0, 0.0

    demo_arm_state = "IDLE"   # IDLE | HOLDING | FAULT
    demo_arm_busy = False
    demo_arm_phase = None
    demo_arm_deadline = 0.0
    pub_div = 0

    while True:
        with DEMO_LOCK:
            if DEMO_OVERRIDE_POSE is not None:
                x, y, th = DEMO_OVERRIDE_POSE
                DEMO_OVERRIDE_POSE = None
            cmd = DEMO_CMD
            visual_twist = DEMO_VISION_TWIST
            if cmd == "Z":
                DEMO_CMD = "S"

        # Process any queued one-shot arm commands (P, D, C, Q, M, H)
        while not DEMO_ARM_CMD_QUEUE.empty():
            arm_cmd = DEMO_ARM_CMD_QUEUE.get_nowait()
            if arm_cmd == "Q":
                handle_uart_arm_line(f"STATE: {demo_arm_state}")
            elif arm_cmd == "M":
                if demo_arm_state == "FAULT":
                    demo_arm_state = "IDLE"
                    demo_arm_busy = False
                    demo_arm_phase = None
                    handle_uart_arm_line("MANUAL RECOVERY ENABLED")
            elif arm_cmd == "H":
                demo_arm_state = "IDLE"
                demo_arm_busy = False
                demo_arm_phase = None
                handle_uart_arm_line("ARM HOME")
            elif arm_cmd == "P":
                if demo_arm_busy:
                    handle_uart_arm_line("ERR: ARM BUSY")
                elif demo_arm_state != "IDLE":
                    handle_uart_arm_line("ERR: NOT READY TO PICK")
                else:
                    demo_arm_busy = True
                    demo_arm_phase = "PICK"
                    demo_arm_deadline = time.monotonic() + 1.8
                    handle_uart_arm_line("PICK START")
            elif arm_cmd == "D":
                if demo_arm_busy:
                    handle_uart_arm_line("ERR: ARM BUSY")
                elif demo_arm_state != "HOLDING":
                    handle_uart_arm_line("ERR: NOT READY TO PLACE")
                else:
                    demo_arm_busy = True
                    demo_arm_phase = "PLACE"
                    demo_arm_deadline = time.monotonic() + 1.8
                    handle_uart_arm_line("PLACE START")
            elif arm_cmd == "C":
                if demo_arm_busy:
                    handle_uart_arm_line("ERR: ARM BUSY")
                elif demo_arm_state != "IDLE":
                    handle_uart_arm_line("ERR: NOT READY TO PICK")
                else:
                    demo_arm_busy = True
                    demo_arm_phase = "CYCLE_PICK"
                    demo_arm_deadline = time.monotonic() + 1.8
                    handle_uart_arm_line("PICK START")

        # Advance simulated arm sequence if active
        if demo_arm_busy and time.monotonic() >= demo_arm_deadline:
            if demo_arm_phase == "PICK":
                demo_arm_state = "HOLDING"
                demo_arm_busy = False
                demo_arm_phase = None
                handle_uart_arm_line("PICK DONE")
            elif demo_arm_phase == "PLACE":
                demo_arm_state = "IDLE"
                demo_arm_busy = False
                demo_arm_phase = None
                handle_uart_arm_line("PLACE DONE")
            elif demo_arm_phase == "CYCLE_PICK":
                demo_arm_state = "HOLDING"
                handle_uart_arm_line("PICK DONE")
                demo_arm_phase = "CYCLE_WAIT"
                demo_arm_deadline = time.monotonic() + 1.0
            elif demo_arm_phase == "CYCLE_WAIT":
                demo_arm_phase = "CYCLE_PLACE"
                demo_arm_deadline = time.monotonic() + 1.8
                handle_uart_arm_line("PLACE START")
            elif demo_arm_phase == "CYCLE_PLACE":
                demo_arm_state = "IDLE"
                demo_arm_busy = False
                demo_arm_phase = None
                handle_uart_arm_line("PLACE DONE")
                handle_uart_arm_line("CYCLE DONE")

        # 50 Hz (20 ms) kinematics step matching Lab16_Tach_UART SysTick rate
        if cmd == "Z":
            x, y, th = 0.0, 0.0, 90.0
            steps_l_f, steps_r_f = 0.0, 0.0
            demo_arm_state = "IDLE"
            demo_arm_busy = False
            demo_arm_phase = None
            reset_arm_state_for_task(TASK_DATA)
        elif not demo_arm_busy:
            if visual_twist is not None and time.monotonic() - visual_twist[2] < .3:
                v, w, _ = visual_twist
                midpoint = math.radians(th) + w * .01
                x += v * 100 * .02 * math.cos(midpoint)
                y += v * 100 * .02 * math.sin(midpoint)
                th = (th + math.degrees(w * .02) + 180) % 360 - 180
                steps_l_f += (v - w * .07) / .16 * 5.2
                steps_r_f += (v + w * .07) / .16 * 5.2
            elif cmd == "F":
                rad = math.radians(th)
                x += 0.32 * math.cos(rad)
                y += 0.32 * math.sin(rad)
                steps_l_f += 5.2
                steps_r_f += 5.2
            elif cmd == "B":
                rad = math.radians(th)
                x -= 0.32 * math.cos(rad)
                y -= 0.32 * math.sin(rad)
                steps_l_f -= 5.2
                steps_r_f -= 5.2
            elif cmd == "L":
                th = (th + 1.2 + 180.0) % 360.0 - 180.0
                steps_l_f -= 2.4
                steps_r_f += 2.4
            elif cmd == "R":
                th = (th - 1.2 + 180.0) % 360.0 - 180.0
                steps_l_f += 2.4
                steps_r_f -= 2.4

        with POSE_LOCK:
            LATEST_POSE["x"] = x
            LATEST_POSE["y"] = y
            LATEST_POSE["theta"] = th

        pub_div += 1
        if pub_div >= 5:
            pub_div = 0
            steps_l = int(round(steps_l_f))
            steps_r = int(round(steps_r_f))
            raw = f"X={x:.1f} cm, Y={y:.1f} cm, Th={th:.1f} deg, L={steps_l}, R={steps_r}"
            BROADCASTER.publish({
                "type": "pose",
                "x": x, "y": y, "theta": th,
                "left": steps_l, "right": steps_r,
                "raw": raw,
            })
        time.sleep(0.02)


def main():
    global TASK_DATA, TASK_PATH, SATEX_BIN, ROBOT_SERVER, DEMO_MODE, VISION_MISSION
    parser = argparse.ArgumentParser(description="TI-RSLK HITL LTL Cover Pick & Place Simulator")
    parser.add_argument("--tcp-host", default="127.0.0.1", help="TCP bind address; use 0.0.0.0 for a Raspberry Pi (default: 127.0.0.1)")
    parser.add_argument("--command-port", type=int, default=5000, help="Laptop-to-Pi command TCP port (default: 5000)")
    parser.add_argument("--telemetry-port", type=int, default=5001, help="Pi-to-laptop telemetry TCP port (default: 5001)")
    parser.add_argument("-t", "--task", default=DEFAULT_TASK, help="Path to SatEX Problem JSON file")
    parser.add_argument("--satex-bin", default=DEFAULT_SATEX_BIN, help="Path to satex CLI binary")
    parser.add_argument("--port-http", type=int, default=8765, help="Local HTTP server port (default: 8765)")
    parser.add_argument("--demo", action="store_true", help="Run built-in simulation without hardware or TCP")
    parser.add_argument("--no-browser", action="store_true", help="Do not auto-open browser")
    parser.add_argument("--vision-delivery", action="store_true", help="RGB/ArUco task inside the original offline HITL simulator")
    parser.add_argument("--seed", type=int, default=None, help="Randomized recipient layout seed")
    args = parser.parse_args()
    if args.vision_delivery and not args.demo:
        parser.error("--vision-delivery requires --demo until physical calibration is available")

    TASK_PATH = args.task
    SATEX_BIN = args.satex_bin

    if args.vision_delivery:
        from hitl_vision import VisionMission
        VISION_MISSION = VisionMission(sys.modules[__name__], args.seed)
        TASK_DATA = VISION_MISSION.task()
    elif os.path.exists(TASK_PATH):
        TASK_DATA = load_and_solve_task(TASK_PATH, SATEX_BIN)
    else:
        print(f"Warning: task file not found at {TASK_PATH}")
        TASK_DATA = {
            "task_id": "cover-pick-place",
            "name": "Cover Pick & Place",
            "ltl_formula": "F(place1 & F(home)) & F(place2 & F(home)) & F(place3 & F(home)) & G(p_i -> !p_j U home)",
            "regions": [],
            "stages": [],
            "plan_steps": [],
            "waypoints": [],
        }
    reset_arm_state_for_task(TASK_DATA)

    DEMO_MODE = args.demo
    if DEMO_MODE:
        threading.Thread(target=demo_loop, daemon=True).start()
    else:
        ROBOT_SERVER = RobotTCPServer(
            args.tcp_host,
            args.command_port,
            args.telemetry_port,
            handle_telemetry_line,
            lambda text: BROADCASTER.publish({"type": "status", "text": text}),
        ).start()
        print(
            f"Robot TCP server: {args.tcp_host}:{ROBOT_SERVER.command_port} (commands), "
            f"{args.tcp_host}:{ROBOT_SERVER.telemetry_port} (telemetry)"
        )

    server = ThreadingHTTPServer(("127.0.0.1", args.port_http), HitlHandler)
    url = f"http://127.0.0.1:{args.port_http}"
    print(f"HITL Simulator running at {url} (Ctrl+C to quit)")
    if not args.no_browser:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down.")
    finally:
        try:
            stop_reach_task()
        except (OSError, RuntimeError):
            pass  # The Pi client also stops the robot when TCP disconnects.
        if ROBOT_SERVER is not None:
            ROBOT_SERVER.close()
        server.server_close()


if __name__ == "__main__":
    main()
