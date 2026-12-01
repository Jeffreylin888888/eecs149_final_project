#!/usr/bin/env python3
"""Hardware-in-the-Loop (HITL) 2D Top-View Simulator & LTL Reach Controller.

Loads a Reach task JSON (default: reach_task.json), renders the start/goal
regions, planned waypoints, and LTL specification in a 2D top-view browser UI,
sends F/B/L/R/S/Z control commands over UART, and reads 10 Hz (X, Y, Theta)
odometry back from Lab16_Tach_UART.

Usage:
  python3 hitl_sim.py                          # auto-detect /dev/cu.usbmodem*
  python3 hitl_sim.py -p /dev/cu.usbmodemM43210051
  python3 hitl_sim.py --demo                   # offline HITL simulation
"""

import argparse
import glob
import http.server
import json
import math
import os
import queue
import re
import select
import socketserver
import subprocess
import sys
import tempfile
import termios
import threading
import time
import webbrowser

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_SPRITE = os.path.join(SCRIPT_DIR, "rslk_top_view.png")
FALLBACK_SPRITE = os.path.join(os.path.dirname(SCRIPT_DIR), "datasheets", "Romi ChassisTopView.png")
DEFAULT_TASK = os.path.join(SCRIPT_DIR, "reach_task.json")
REACH_AVOID_TASK = os.path.join(SCRIPT_DIR, "reach_avoid_task.json")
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
<title>TI-RSLK MAX — HITL LTL Reach Visualizer</title>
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
    width: 320px;
    background: var(--panel);
    border-left: 1px solid var(--border);
    padding: 16px;
    display: flex;
    flex-direction: column;
    gap: 12px;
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
    padding: 11px;
  }
  .card-title {
    font-size: 11px;
    text-transform: uppercase;
    letter-spacing: 0.7px;
    color: var(--muted);
    margin-bottom: 8px;
  }
  .grid2 { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }
  .metric-label { font-size: 11px; color: var(--muted); }
  .metric-val {
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
    font-size: 18px;
    font-weight: 700;
    color: var(--accent);
    margin-top: 2px;
  }
  .btn-row { display: flex; gap: 6px; flex-wrap: wrap; }
  button {
    background: #1e293b;
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 7px 11px;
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
      <div class="sub">LTL Reach Task &amp; 10 Hz UART Control</div>
    </div>

    <div class="badge">
      <span class="dot" id="status-dot"></span>
      <span id="status-text">Connecting...</span>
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
          <div class="metric-val" id="val-steps" style="font-size:15px">0 / 0</div>
        </div>
        <div>
          <div class="metric-label">Last UART Tx</div>
          <div class="metric-val" id="val-tx" style="color:#f59e0b">—</div>
        </div>
      </div>
    </div>

    <div class="card">
      <div class="card-title">LTL Task &amp; UART Control</div>
      <select id="sel-task" style="width:100%;margin-bottom:8px;padding:6px 8px;border-radius:6px;background:#1e293b;color:#f1f5f9;border:1px solid #334155;font-size:12px;">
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
      <div class="card-title">UART Stream (<span id="val-cnt">0</span> msgs)</div>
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

const ROBOT_WIDTH_CM = 14.9;
const ROBOT_HEIGHT_CM = 16.3;

const state = {
  x: 0.0,
  y: 0.0,
  theta: 90.0,
  left: 0,
  right: 0,
  trail: [{ x: 0.0, y: 0.0 }],
  pxPerCm: 6.5,
  camX: 18.0,
  camY: 20.0,
  timestamps: [],
  msgCount: 0,
  hz: 0.0,
  task: null,
  taskStatus: "READY",
  goalReached: false,
  lastTx: "—",
};

// Load Reach task JSON
fetch("/task")
  .then((r) => r.json())
  .then((t) => {
    state.task = t;
    // Center camera on task regions
    const goal = t.regions.find((r) => r.role === "goal");
    if (goal) {
      state.camX = (0 + (goal.bounds.x_min + goal.bounds.x_max) / 2) / 2;
      state.camY = (0 + (goal.bounds.y_min + goal.bounds.y_max) / 2) / 2;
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
  state.camX = 18.0; state.camY = 20.0; state.pxPerCm = 6.5;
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

function draw() {
  const w = canvas.clientWidth;
  const h = canvas.clientHeight;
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

  // 2. Task Regions (Start & Final Reach Goal Area) + Obstacles + Planned Waypoints
  if (state.task) {
    for (const reg of state.task.regions || []) {
      if (reg.role !== "goal" && reg.role !== "start") continue;
      const b = reg.bounds;
      const tl = worldToScreen(b.x_min, b.y_max);
      const br = worldToScreen(b.x_max, b.y_min);
      const rw = br.sx - tl.sx;
      const rh = br.sy - tl.sy;
      const isGoal = reg.role === "goal";
      const reached = isGoal && (state.goalReached || inBounds(state.x, state.y, b));
      if (reached) state.goalReached = true;

      ctx.save();
      if (isGoal) {
        ctx.fillStyle = reached ? "rgba(34, 197, 94, 0.28)" : "rgba(34, 197, 94, 0.14)";
        ctx.strokeStyle = reached ? "#4ade80" : "#22c55e";
        ctx.lineWidth = reached ? 3 : 2;
      } else {
        ctx.fillStyle = "rgba(148, 163, 184, 0.08)";
        ctx.strokeStyle = "#64748b";
        ctx.lineWidth = 1.5;
        ctx.setLineDash([5, 5]);
      }
      ctx.fillRect(tl.sx, tl.sy, rw, rh);
      ctx.strokeRect(tl.sx, tl.sy, rw, rh);

      ctx.fillStyle = isGoal ? (reached ? "#86efac" : "#4ade80") : "#94a3b8";
      ctx.font = "bold 12px sans-serif";
      const label = isGoal ? (reached ? "GOAL REACHED ✓" : "GOAL AREA") : reg.name.toUpperCase();
      ctx.fillText(label, tl.sx + 8, tl.sy + 18);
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
      ctx.lineWidth = 1.8;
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
        ctx.arc(p.sx, p.sy, 4, 0, Math.PI * 2);
        ctx.fill();
        ctx.fillStyle = "#fcd34d";
        ctx.font = "11px ui-monospace, monospace";
        ctx.fillText(`WP${i}`, p.sx + 6, p.sy - 6);
      }
      ctx.restore();
    }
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

  // 4. Robot top-view sprite + heading arrow
  const pos = worldToScreen(state.x, state.y);
  const rw = ROBOT_WIDTH_CM * state.pxPerCm;
  const rh = ROBOT_HEIGHT_CM * state.pxPerCm;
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
  ctx.restore();

  // 5. Top-left HUD: Pose + Message Rate
  ctx.save();
  ctx.fillStyle = "rgba(15, 23, 42, 0.82)";
  ctx.strokeStyle = "#334155";
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.roundRect(12, 12, 245, 58, 8);
  ctx.fill();
  ctx.stroke();
  ctx.fillStyle = "#f1f5f9";
  ctx.font = "12px ui-monospace, SFMono-Regular, Menlo, monospace";
  ctx.fillText(`X:${state.x.toFixed(1)}  Y:${state.y.toFixed(1)}  Th:${state.theta.toFixed(1)}°`, 22, 33);
  ctx.fillStyle = "#38bdf8";
  ctx.fillText(`Rate: ${state.hz.toFixed(1)} Hz  |  Tx: ${state.lastTx}`, 22, 54);
  ctx.restore();

  // 6. Top-right Corner HUD: LTL Task Specification from JSON
  if (state.task) {
    const boxW = 275;
    const boxH = 86;
    const bx = w - boxW - 12;
    const by = 12;
    const goal = state.task.regions.find((r) => r.role === "goal");
    const gStr = goal
      ? `X∈[${goal.bounds.x_min}, ${goal.bounds.x_max}], Y∈[${goal.bounds.y_min}, ${goal.bounds.y_max}] cm`
      : "";
    ctx.save();
    ctx.fillStyle = "rgba(15, 23, 42, 0.86)";
    ctx.strokeStyle = state.goalReached ? "#22c55e" : "#334155";
    ctx.lineWidth = state.goalReached ? 2 : 1;
    ctx.beginPath();
    ctx.roundRect(bx, by, boxW, boxH, 8);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = "#94a3b8";
    ctx.font = "bold 11px sans-serif";
    ctx.fillText(`TASK SPEC: ${state.task.name.toUpperCase()}`, bx + 12, by + 20);

    ctx.fillStyle = "#f8fafc";
    ctx.font = "12px ui-monospace, SFMono-Regular, Menlo, monospace";
    ctx.fillText(`LTL: ${state.task.ltl_formula}`, bx + 12, by + 39);

    ctx.fillStyle = "#cbd5e1";
    ctx.font = "11px ui-monospace, SFMono-Regular, Menlo, monospace";
    ctx.fillText(`Goal: ${gStr}`, bx + 12, by + 57);

    const statusLabel = state.goalReached ? "GOAL REACHED ✓" : state.taskStatus;
    ctx.fillStyle = state.goalReached ? "#4ade80" : "#f59e0b";
    ctx.font = "bold 11px ui-monospace, SFMono-Regular, Menlo, monospace";
    ctx.fillText(`Status: ${statusLabel}`, bx + 12, by + 75);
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
  if (msg.type === "status") {
    statusText.textContent = msg.text;
    return;
  }
  if (msg.type === "task_update") {
    state.task = msg.task;
    state.goalReached = false;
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
    const lines = logEl.textContent === "Waiting for telemetry..."
      ? []
      : logEl.textContent.split("\n");
    lines.push(msg.raw);
    if (lines.length > 25) lines.shift();
    logEl.textContent = lines.join("\n");
    logEl.scrollTop = logEl.scrollHeight;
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
        q = queue.Queue(maxsize=64)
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
SERIAL_FD = None
SERIAL_LOCK = threading.Lock()
POSE_LOCK = threading.Lock()
LATEST_POSE = {"x": 0.0, "y": 0.0, "theta": 90.0}
DEMO_CMD = "S"
DEMO_OVERRIDE_POSE = None
REACH_STOP_EVENT = threading.Event()
REACH_THREAD = None


def send_uart_cmd(cmd_char):
    global DEMO_CMD
    cmd_char = cmd_char.upper()[:1]
    with SERIAL_LOCK:
        if SERIAL_FD is not None:
            os.write(SERIAL_FD, cmd_char.encode("ascii"))
        else:
            DEMO_CMD = cmd_char
    BROADCASTER.publish({"type": "task_status", "status": "MANUAL" if REACH_STOP_EVENT.is_set() else "EXECUTING", "tx": cmd_char})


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
    for reg in problem.get("workspace", {}).get("regions", []):
        name = reg["name"]
        role = "goal" if name == "goal" else ("start" if name == "start" else "arena")
        regions.append({
            "name": name,
            "role": role,
            "bounds": halfspace_to_bounds(reg["A"], reg["b"]),
        })

    obstacles = []
    for obs in problem.get("workspace", {}).get("obstacles", []):
        obstacles.append({
            "name": obs["name"],
            "bounds": halfspace_to_bounds(obs["A"], obs["b"]),
        })

    spec = problem.get("specification", {})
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
            "--max-horizon", "15",
            "--output", tmpdir,
        ]
        subprocess.run(cmd, capture_output=True, text=True, check=True)
        result_path = os.path.join(tmpdir, "result.json")
        with open(result_path, "r", encoding="utf-8") as rf:
            result = json.load(rf)

    if result.get("status") != "sat":
        raise RuntimeError(f"SatEX failed to find a plan: status={result.get('status')}")

    raw_states = result["states"][robot_name]
    waypoints = [[float(s[pos_idx[0]]), float(s[pos_idx[1]])] for s in raw_states]
    print(
        f"SatEX solved '{problem.get('name', 'task')}' from {robot['initial_state']} "
        f"in horizon={result.get('horizon')} ({result.get('stats', {}).get('search_elapsed', 0):.3f}s) "
        f"-> waypoints: {waypoints}"
    )

    return {
        "name": problem.get("name", "Simple Reach"),
        "ltl_formula": ltl_str,
        "specification": spec,
        "regions": regions,
        "obstacles": obstacles,
        "waypoints": waypoints,
        "solver_horizon": result.get("horizon"),
    }


def reach_controller_loop():
    """Plan from current (X, Y) using SatEX and send F/L/R/S over UART from any orientation."""
    global TASK_DATA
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
        send_uart_cmd("S")
        return

    waypoints = TASK_DATA.get("waypoints", [[start_x, start_y]])
    gx, gy = goal_center(TASK_DATA)

    wp_idx = 1 if len(waypoints) > 1 else 0
    while not REACH_STOP_EVENT.is_set():
        with POSE_LOCK:
            x = LATEST_POSE["x"]
            y = LATEST_POSE["y"]
            th = LATEST_POSE["theta"]

        if in_goal(x, y, TASK_DATA):
            send_uart_cmd("S")
            BROADCASTER.publish({"type": "task_status", "status": "GOAL REACHED ✓", "tx": "S"})
            return

        if wp_idx < len(waypoints):
            wx, wy = waypoints[wp_idx]
        else:
            wx, wy = gx, gy

        dx = wx - x
        dy = wy - y
        dist = math.hypot(dx, dy)

        if dist < 2.5:
            if wp_idx < len(waypoints):
                wp_idx += 1
                continue
            else:
                send_uart_cmd("S")
                BROADCASTER.publish({"type": "task_status", "status": "GOAL REACHED ✓", "tx": "S"})
                return

        target_deg = math.degrees(math.atan2(dy, dx))
        err_deg = (target_deg - th + 180.0) % 360.0 - 180.0

        if abs(err_deg) > 8.0:
            cmd = "L" if err_deg > 0 else "R"
        else:
            cmd = "F"

        send_uart_cmd(cmd)
        step_label = f"WP {min(wp_idx, len(waypoints) - 1)}/{max(1, len(waypoints) - 1)}"
        BROADCASTER.publish({
            "type": "task_status",
            "status": f"EXECUTING ({step_label})",
            "tx": cmd,
        })
        time.sleep(0.1)

    send_uart_cmd("S")
    BROADCASTER.publish({"type": "task_status", "status": "STOPPED", "tx": "S"})


def start_reach_task():
    global REACH_THREAD
    stop_reach_task()
    REACH_STOP_EVENT.clear()
    REACH_THREAD = threading.Thread(target=reach_controller_loop, daemon=True)
    REACH_THREAD.start()


def stop_reach_task():
    global REACH_THREAD
    REACH_STOP_EVENT.set()
    if REACH_THREAD is not None and REACH_THREAD.is_alive():
        REACH_THREAD.join(timeout=0.5)
    send_uart_cmd("S")


class HitlHandler(http.server.BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        pass

    def do_GET(self):
        if self.path in ("/", "/index.html"):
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
            if action == "select_task":
                global TASK_PATH, TASK_DATA
                stop_reach_task()
                choice = body.get("task", "reach")
                TASK_PATH = REACH_AVOID_TASK if choice == "reach-avoid" else DEFAULT_TASK
                with POSE_LOCK:
                    sx, sy = LATEST_POSE["x"], LATEST_POSE["y"]
                if os.path.exists(TASK_PATH):
                    TASK_DATA = load_and_solve_task(TASK_PATH, SATEX_BIN, start_xy=(sx, sy))
                    BROADCASTER.publish({"type": "task_update", "task": TASK_DATA})
                    BROADCASTER.publish({"type": "task_status", "status": "READY", "tx": "S"})
            elif action == "run_reach":
                start_reach_task()
            elif action == "stop_reach":
                stop_reach_task()
            elif action == "set_pose":
                global DEMO_OVERRIDE_POSE
                with SERIAL_LOCK:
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
                REACH_STOP_EVENT.set()
                send_uart_cmd(str(cmd))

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


def configure_serial(fd, baud):
    baud_const = getattr(termios, f"B{baud}")
    attrs = termios.tcgetattr(fd)
    attrs[0] &= ~(
        termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP
        | termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON
    )
    attrs[1] &= ~termios.OPOST
    attrs[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
    attrs[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
    attrs[3] &= ~(
        termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN
    )
    attrs[4] = baud_const
    attrs[5] = baud_const
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)


def serial_reader_loop(port, baud):
    global SERIAL_FD
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    configure_serial(fd, baud)
    termios.tcflush(fd, termios.TCIOFLUSH)
    with SERIAL_LOCK:
        SERIAL_FD = fd
    BROADCASTER.publish({"type": "status", "text": f"Connected: {os.path.basename(port)}"})

    buf = b""
    try:
        while True:
            rlist, _, _ = select.select([fd], [], [], 0.25)
            if not rlist:
                continue
            chunk = os.read(fd, 1024)
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line_bytes, buf = buf.split(b"\n", 1)
                line = line_bytes.decode("ascii", errors="replace").strip()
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
    finally:
        with SERIAL_LOCK:
            SERIAL_FD = None
        os.close(fd)


def demo_loop():
    """Simulates Lab16_Tach_UART responding to F/B/L/R/S/Z at 10 Hz."""
    global DEMO_CMD, DEMO_OVERRIDE_POSE
    BROADCASTER.publish({"type": "status", "text": "Demo Mode (10 Hz)"})
    x, y, th = 0.0, 0.0, 90.0
    steps_l, steps_r = 0, 0

    while True:
        with SERIAL_LOCK:
            if DEMO_OVERRIDE_POSE is not None:
                x, y, th = DEMO_OVERRIDE_POSE
                DEMO_OVERRIDE_POSE = None
            cmd = DEMO_CMD
            if cmd == "Z":
                DEMO_CMD = "S"

        if cmd == "Z":
            x, y, th = 0.0, 0.0, 90.0
            steps_l, steps_r = 0, 0
        elif cmd == "F":
            rad = math.radians(th)
            x += 1.6 * math.cos(rad)
            y += 1.6 * math.sin(rad)
            steps_l += 26
            steps_r += 26
        elif cmd == "B":
            rad = math.radians(th)
            x -= 1.6 * math.cos(rad)
            y -= 1.6 * math.sin(rad)
            steps_l -= 26
            steps_r -= 26
        elif cmd == "L":
            th = (th + 6.0 + 180.0) % 360.0 - 180.0
            steps_l -= 12
            steps_r += 12
        elif cmd == "R":
            th = (th - 6.0 + 180.0) % 360.0 - 180.0
            steps_l += 12
            steps_r -= 12

        with POSE_LOCK:
            LATEST_POSE["x"] = x
            LATEST_POSE["y"] = y
            LATEST_POSE["theta"] = th

        raw = f"X={x:.1f} cm, Y={y:.1f} cm, Th={th:.1f} deg, L={steps_l}, R={steps_r}"
        BROADCASTER.publish({
            "type": "pose",
            "x": x, "y": y, "theta": th,
            "left": steps_l, "right": steps_r,
            "raw": raw,
        })
        time.sleep(0.1)


def find_default_port():
    ports = sorted(glob.glob("/dev/cu.usbmodem*"))
    return ports[0] if ports else None


def main():
    global TASK_DATA, TASK_PATH, SATEX_BIN
    parser = argparse.ArgumentParser(description="TI-RSLK HITL LTL Reach Simulator")
    parser.add_argument("-p", "--port", default=None, help="Serial port (default: auto-detect /dev/cu.usbmodem*)")
    parser.add_argument("-b", "--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument("-t", "--task", default=DEFAULT_TASK, help="Path to SatEX Problem JSON file")
    parser.add_argument("--satex-bin", default=DEFAULT_SATEX_BIN, help="Path to satex CLI binary")
    parser.add_argument("--port-http", type=int, default=8765, help="Local HTTP server port (default: 8765)")
    parser.add_argument("--demo", action="store_true", help="Run simulated robot without hardware")
    parser.add_argument("--no-browser", action="store_true", help="Do not auto-open browser")
    args = parser.parse_args()

    TASK_PATH = args.task
    SATEX_BIN = args.satex_bin

    if os.path.exists(TASK_PATH):
        TASK_DATA = load_and_solve_task(TASK_PATH, SATEX_BIN)
    else:
        print(f"Warning: task file not found at {TASK_PATH}")
        TASK_DATA = {"name": "Simple Reach", "ltl_formula": "F (r1 in goal)", "regions": [], "waypoints": []}

    if args.demo:
        t = threading.Thread(target=demo_loop, daemon=True)
    else:
        serial_port = args.port or find_default_port()
        if not serial_port:
            print("No /dev/cu.usbmodem* port found. Pass -p <port> or run with --demo.")
            sys.exit(1)
        print(f"Listening on {serial_port} at {args.baud} baud...")
        t = threading.Thread(target=serial_reader_loop, args=(serial_port, args.baud), daemon=True)
    t.start()

    server = ThreadingHTTPServer(("127.0.0.1", args.port_http), HitlHandler)
    url = f"http://127.0.0.1:{args.port_http}"
    print(f"HITL Reach Visualizer running at {url} (Ctrl+C to quit)")
    if not args.no_browser:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down.")
        stop_reach_task()
        server.shutdown()


if __name__ == "__main__":
    main()
