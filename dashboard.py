import argparse
import base64
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import shutil
import socket
import struct
import subprocess
import tempfile
import threading
import time
import zlib
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlparse

import verify

REPORT_JSON = Path(__file__).resolve().parent / "verification_report.json"
REPORT_MD = Path(__file__).resolve().parent / "verification_report.md"

# v2 telemetry: original fields + fault/reset/heartbeat/camera fields (must match telemetry_bridge.c)
PKT_FMT = "<IiiiIIIQQfHHHHHH I 8f 8f i i i I I I I I i"
PKT_SIZE = struct.calcsize(PKT_FMT)
TELEMETRY_MAGIC = 0x514E5838
FRAME_MAGIC = 0x46524D38
CAM_INGEST_MAGIC = 0x43414D38
MAX_UPLOAD_BYTES = 200 * 1024 * 1024
FRAME_MAX_AGE_S = 2.0

RESET_REASONS = {
    0: "accepted",
    1: "no fresh vision heartbeat",
    2: "hazard still present in the zone",
    3: "scene not clear long enough / background baseline still settling",
    4: "zone polygon invalid",
}

FAULT_NAMES = {
    0: "none", 1: "power-up interlock (reset required)", 2: "intrusion", 3: "vision heartbeat lost",
    4: "stale camera frame", 5: "invalid vision report", 6: "invalid zone polygon", 7: "vision/gate zone mismatch",
    8: "learning background (keep the zone clear)",
}


def encode_png_gray(w, h, pixels):
    """8-bit grayscale PNG from raw pixels (stdlib only). ~10x smaller than raw and decoded natively by the browser."""
    raw = b"".join(b"\x00" + pixels[y * w:(y + 1) * w] for y in range(h))

    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 0, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 1)) + chunk(b"IEND", b""))


def poll_telemetry(ip, port, timeout=0.25):
    """One status poll. Returns a dict, or None if the node did not answer with a valid packet.
    The UI must treat None as 'state unknown, assume stopped' - never as 'unchanged'."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(timeout)
    try:
        sock.sendto(b"POLL", (ip, port))
        data, _ = sock.recvfrom(4096)
    except OSError:
        return None
    finally:
        sock.close()
    if len(data) < PKT_SIZE:
        return None
    f = struct.unpack(PKT_FMT, data[:PKT_SIZE])
    if f[0] != TELEMETRY_MAGIC:
        return None
    npts = f[16]
    return {
        "ok": True,
        "state": f[1], "latched": f[2], "latch_enabled": f[3], "trip_count": f[4], "ossd_mv": f[5],
        "frame_id": f[6], "latency_us": f[7], "last_trip_us": f[8], "dist_px": f[9],
        "bbox": list(f[10:14]), "frame_w": f[14], "frame_h": f[15],
        "pts": [{"x": f[17 + i], "y": f[25 + i]} for i in range(min(npts, 8))],
        "fault_reason": f[33], "reset_ready": f[34], "last_reset_result": f[35],
        "reset_refusals": f[36], "clear_streak": f[37], "stream_epoch": f[38],
        "heartbeat_age_ms": f[39], "cam_age_ms": f[40], "test_hooks": f[41],
    }


HTML_PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<meta name="color-scheme" content="dark">
<title>Workcell Guard</title>
<style>
  :root {
    /* One neutral ramp. Colour is reserved for state (ok / warning / stopped) and the one accent. */
    --deep: #0f0f10;
    --bg: #141415;
    --card: #19191b;
    --raised: #232325;
    --line: rgba(237, 237, 237, 0.08);
    --line-strong: rgba(237, 237, 237, 0.14);
    --text: #ededed;
    --text-2: #a1a1a6;
    --text-3: #85858b;
    --ok: #4cc38a;
    --warn: #e5a437;
    --danger: #e5484d;
    --accent: #5bb5e8;
    --mono: "Cascadia Mono", "SF Mono", ui-monospace, Consolas, "Liberation Mono", monospace;
    --sans: "Segoe UI Variable Text", "Segoe UI", system-ui, -apple-system, "Helvetica Neue", sans-serif;
    --ease: cubic-bezier(0.22, 1, 0.36, 1);
  }

  * { box-sizing: border-box; }
  body {
    margin: 0; background: var(--bg); color: var(--text);
    font-family: var(--sans); font-size: 14px; line-height: 20px;
    -webkit-font-smoothing: antialiased;
  }
  :focus-visible { outline: 2px solid var(--accent); outline-offset: 2px; }

  /* ---- header ---- */
  .topbar { position: sticky; top: 0; z-index: 20; background: var(--deep); border-bottom: 1px solid var(--line); }
  .topbar-inner {
    max-width: 1600px; margin: 0 auto; padding: 12px 32px;
    display: flex; justify-content: space-between; align-items: center; gap: 16px;
  }
  .brand h1 { margin: 0; font-size: 16px; line-height: 20px; font-weight: 500; }
  .brand span { display: block; font-size: 12px; line-height: 16px; color: var(--text-3); font-family: var(--mono); }
  .top-actions { display: flex; align-items: center; gap: 16px; }
  .heartbeat { font-family: var(--mono); font-size: 12px; color: var(--text-3); font-variant-numeric: tabular-nums; white-space: nowrap; }
  .heartbeat b { font-weight: 400; color: var(--text-2); }

  .status-pill {
    display: inline-flex; align-items: center; gap: 8px; height: 32px; padding: 0 12px;
    border-radius: 8px; border: 1px solid var(--line-strong); background: var(--card);
    font-size: 13px; font-weight: 500; color: var(--text); white-space: nowrap;
  }
  .status-dot { width: 8px; height: 8px; border-radius: 50%; background: var(--text-3); flex: none; }
  .status-pill.SAFE_RUN .status-dot { background: var(--ok); }
  .status-pill.WARN_SLS .status-dot { background: var(--warn); }
  .status-pill.INTRUSION_HALT .status-dot { background: var(--danger); }
  .status-pill.WATCHDOG_FAULT .status-dot { background: var(--danger); }

  /* ---- page ---- */
  .container { max-width: 1600px; margin: 0 auto; padding: 24px 32px 48px; display: flex; flex-direction: column; gap: 24px; }

  .kpi-grid { display: grid; grid-template-columns: 1.3fr repeat(4, 1fr); gap: 16px; }
  .kpi { background: var(--card); border: 1px solid var(--line); border-radius: 12px; padding: 16px 20px; min-width: 0; }
  .kpi-label { font-size: 13px; color: var(--text-2); }
  .kpi-value {
    margin-top: 4px; font-family: var(--mono); font-size: 28px; line-height: 36px; font-weight: 500;
    font-variant-numeric: tabular-nums; white-space: nowrap; overflow: hidden; text-overflow: ellipsis;
  }
  .kpi-value.small { font-size: 16px; line-height: 36px; }
  .kpi-sub { margin-top: 4px; font-size: 12px; line-height: 16px; color: var(--text-3); font-family: var(--mono); font-variant-numeric: tabular-nums; }

  .workspace { display: grid; grid-template-columns: 1.6fr 1fr; gap: 24px; align-items: start; }
  .right-stack { display: flex; flex-direction: column; gap: 24px; }
  .panel { background: var(--card); border: 1px solid var(--line); border-radius: 12px; overflow: hidden; }
  .panel-header {
    padding: 12px 20px; border-bottom: 1px solid var(--line);
    display: flex; justify-content: space-between; align-items: center; gap: 12px; min-height: 48px;
  }
  .panel-title { font-size: 14px; font-weight: 500; }
  .panel-meta { font-family: var(--mono); font-size: 12px; color: var(--text-3); }
  .panel-body { padding: 20px; }
  .vf-line { display: flex; flex-wrap: wrap; align-items: baseline; gap: 4px 16px; padding: 14px 20px; border-bottom: 1px solid var(--line); font-size: 13px; color: var(--text-2); }
  .vf-line b { font-weight: 500; color: var(--text); font-variant-numeric: tabular-nums; }
  .vf-line .bad { color: var(--danger); }
  .vf-table { width: 100%; border-collapse: collapse; font-size: 13px; }
  .vf-table th { text-align: left; font-weight: 400; color: var(--text-3); padding: 10px 20px; border-bottom: 1px solid var(--line); }
  .vf-table td { padding: 12px 20px; border-bottom: 1px solid var(--line); font-variant-numeric: tabular-nums; vertical-align: top; }
  .vf-table tr:last-child td { border-bottom: none; }
  .vf-table .num { text-align: right; font-family: var(--mono); }
  .vf-table .sub { display: block; color: var(--text-3); font-size: 12px; margin-top: 2px; }
  .vf-res { font-family: var(--mono); font-size: 12px; }
  .vf-res.pass { color: var(--ok); }
  .vf-res.fail { color: var(--danger); }
  .vf-res.run { color: var(--warn); }
  .vf-foot { display: flex; flex-wrap: wrap; align-items: center; gap: 12px; padding: 14px 20px; border-top: 1px solid var(--line); font-size: 12px; color: var(--text-3); }
  .vf-foot a { color: var(--text-2); }
  .vf-empty { padding: 24px 20px; color: var(--text-3); font-size: 13px; }
  @media (max-width: 720px) { .vf-table th:nth-child(n+3), .vf-table td:nth-child(n+3) { display: none; } }

  .viewport-wrap {
    position: relative; background: var(--deep); border: 1px solid var(--line); border-radius: 8px;
    overflow: hidden; aspect-ratio: 4 / 3; cursor: crosshair;
  }
  canvas { width: 100%; height: 100%; display: block; }

  .toolbar-strip { display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center; gap: 12px; margin-top: 16px; }
  .legend { display: flex; flex-wrap: wrap; gap: 16px; font-size: 12px; color: var(--text-2); }
  .legend-item { display: inline-flex; align-items: center; gap: 8px; }
  .swatch { width: 8px; height: 8px; border-radius: 50%; }

  .twin-wrap { background: var(--deep); border: 1px solid var(--line); border-radius: 8px; overflow: hidden; }
  .relay-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 12px; margin-top: 16px; }
  .relay-box { background: var(--raised); border-radius: 8px; padding: 8px 12px; min-width: 0; }
  .relay-lbl { font-size: 12px; line-height: 16px; color: var(--text-3); }
  .relay-val { margin-top: 4px; font-family: var(--mono); font-size: 13px; font-weight: 500; font-variant-numeric: tabular-nums; }

  /* ---- controls ---- */
  .btn-row { display: flex; flex-wrap: wrap; gap: 8px; }
  button {
    flex: 1; height: 32px; padding: 0 12px; border-radius: 8px;
    font-family: var(--sans); font-size: 13px; font-weight: 500; line-height: 1;
    cursor: pointer; border: 1px solid var(--line-strong);
    background: var(--raised); color: var(--text);
    transition: background-color 140ms var(--ease), border-color 140ms var(--ease), color 140ms var(--ease);
  }
  button:hover { background: #2c2c2f; }
  button:active { transform: scale(0.98); }
  button:disabled { opacity: 0.4; cursor: not-allowed; transform: none; }
  button.primary { background: var(--text); color: var(--deep); border-color: var(--text); box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.4); }
  button.primary:hover { background: #fff; }
  button.danger-btn { color: var(--danger); border-color: rgba(229, 72, 77, 0.35); background: transparent; }
  button.danger-btn:hover { background: rgba(229, 72, 77, 0.10); }
  button.compact { flex: 0 0 auto; height: 28px; padding: 0 10px; font-size: 12px; }
  .top-actions button { flex: 0 0 auto; }

  .dropzone {
    border: 1px dashed var(--line-strong); background: transparent; border-radius: 8px;
    padding: 16px; text-align: center; cursor: pointer;
    transition: border-color 140ms var(--ease), background-color 140ms var(--ease);
  }
  .dropzone:hover, .dropzone.dragover { border-color: var(--accent); background: var(--raised); }
  .dropzone-title { font-size: 13px; font-weight: 500; overflow-wrap: anywhere; }
  .dropzone-sub { margin-top: 4px; font-size: 12px; color: var(--text-3); }
  .feed-actions { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; margin-top: 12px; }
  .feed-actions button { flex: none; }

  /* ---- event log ---- */
  .console-box { background: var(--deep); font-family: var(--mono); font-size: 12px; line-height: 20px; height: 240px; overflow-y: auto; padding: 8px 20px; }
  .log-line { display: flex; gap: 12px; padding: 0; }
  .log-ts { color: var(--text-3); flex-shrink: 0; font-variant-numeric: tabular-nums; }
  .log-tag { flex-shrink: 0; width: 88px; }
  .log-ok .log-tag { color: var(--ok); }
  .log-warn .log-tag { color: var(--warn); }
  .log-danger .log-tag { color: var(--danger); }
  .log-line > span:last-child { color: var(--text-2); }
  .log-danger > span:last-child { color: var(--text); }
  .filters { display: flex; align-items: center; gap: 4px; }
  .filter-btn { flex: 0 0 auto; height: 28px; padding: 0 10px; font-size: 12px; background: transparent; border-color: transparent; color: var(--text-2); }
  .filter-btn:hover { background: var(--raised); }
  .filter-btn.active { background: var(--raised); border-color: var(--line-strong); color: var(--text); }

  /* ---- process map ---- */
  .section-head { display: flex; align-items: baseline; justify-content: space-between; margin-bottom: 12px; }
  .section-head h2 { margin: 0; font-size: 14px; font-weight: 500; }
  .topo-grid { display: grid; grid-template-columns: repeat(5, 1fr); gap: 16px; }
  .topo-node { background: var(--card); border: 1px solid var(--line); border-radius: 12px; padding: 16px; min-width: 0; }
  .topo-prio { font-family: var(--mono); font-size: 12px; color: var(--text-3); }
  .topo-name { margin: 4px 0; font-family: var(--mono); font-size: 13px; font-weight: 500; overflow-wrap: anywhere; }
  .topo-desc { font-size: 12px; line-height: 16px; color: var(--text-2); }

  .view-only {
    position: fixed; right: 16px; bottom: 16px; z-index: 50; padding: 4px 8px; border-radius: 4px;
    background: var(--raised); color: var(--text-2); border: 1px solid var(--line-strong);
    font: 12px/16px var(--mono);
  }

  @media (max-width: 1200px) {
    .kpi-grid { grid-template-columns: repeat(2, 1fr); }
    .workspace { grid-template-columns: 1fr; }
    .topo-grid { grid-template-columns: repeat(2, 1fr); }
  }
  @media (max-width: 720px) {
    .topbar-inner, .container { padding-left: 16px; padding-right: 16px; }
    .topbar-inner { flex-wrap: wrap; }
    .heartbeat { display: none; }
    .kpi-grid, .topo-grid, .relay-grid, .feed-actions { grid-template-columns: 1fr; }
    .panel-header { flex-wrap: wrap; }
    .panel-body { padding: 16px; }
  }
</style>
</head>
<body>

<header class="topbar">
  <div class="topbar-inner">
    <div class="brand">
      <h1>Workcell Guard</h1>
      <span>Virtual light curtain &middot; QNX 8.0 &middot; /dev/safety_gate</span>
    </div>
    <div class="top-actions">
      <div class="heartbeat">Vision heartbeat <b id="hbText">&mdash;</b></div>
      <button onclick="resetGate()">Reset</button>
      <div id="stateBadge" class="status-pill">
        <span class="status-dot"></span>
        <span id="stateText">Connecting</span>
      </div>
    </div>
  </div>
</header>

<main class="container">
  <section class="kpi-grid">
    <div class="kpi">
      <div class="kpi-label">Safety output</div>
      <div class="kpi-value" id="mOssd" style="color:var(--ok);">24.0 V DC</div>
      <div class="kpi-sub" id="mBrake">Brake released</div>
    </div>
    <div class="kpi">
      <div class="kpi-label">Gate latency</div>
      <div class="kpi-value" id="mLatency">&mdash;</div>
      <div class="kpi-sub" id="mTripLat">Last trip: none</div>
    </div>
    <div class="kpi">
      <div class="kpi-label">Clearance to zone</div>
      <div class="kpi-value" id="mDist">&mdash;</div>
      <div class="kpi-sub">Warn 45 px &middot; stop 15 px</div>
    </div>
    <div class="kpi">
      <div class="kpi-label">Frame</div>
      <div class="kpi-value" id="mFrame">#0</div>
      <div class="kpi-sub" id="mTrips">Trips: 0</div>
    </div>
    <div class="kpi">
      <div class="kpi-label">Video source</div>
      <div class="kpi-value small" id="mSource">Synthetic stream</div>
      <div class="kpi-sub">320&times;240 &middot; shared memory</div>
    </div>
  </section>

  <section class="workspace">
    <div class="panel">
      <div class="panel-header">
        <span class="panel-title">Camera view and protection zone</span>
        <span class="panel-meta">Drag a point to reshape &middot; double-click an edge to add one</span>
      </div>
      <div class="panel-body">
        <div class="viewport-wrap">
          <canvas id="camCanvas" width="960" height="720"></canvas>
        </div>
        <div class="toolbar-strip">
          <div class="legend">
            <span class="legend-item"><span class="swatch" style="background:var(--ok);"></span>Clear (24 V)</span>
            <span class="legend-item"><span class="swatch" style="background:var(--warn);"></span>Warning, reduced speed</span>
            <span class="legend-item"><span class="swatch" style="background:var(--danger);"></span>Stopped (0 V)</span>
          </div>
          <div class="btn-row" style="flex:0 0 auto;">
            <button class="compact" onclick="presetPoly('right')">Right hazard</button>
            <button class="compact" onclick="presetPoly('trap')">Angled table</button>
            <button class="compact" onclick="presetPoly('lshape')">L-guard</button>
          </div>
        </div>
      </div>
    </div>

    <div class="right-stack">
      <div class="panel">
        <div class="panel-header">
          <span class="panel-title">Simulated 40-ton servo press</span>
          <span class="panel-meta" id="pressMode">Nominal 100%</span>
        </div>
        <div class="panel-body">
          <div class="twin-wrap">
            <canvas id="pressCanvas" width="480" height="212"></canvas>
          </div>
          <div class="relay-grid">
            <div class="relay-box">
              <div class="relay-lbl">Safety outputs</div>
              <div class="relay-val" id="rOssd" style="color:var(--ok);">24.0 V / 24.0 V</div>
            </div>
            <div class="relay-box">
              <div class="relay-lbl">Press speed</div>
              <div class="relay-val" id="rRpm" style="color:var(--ok);">120 SPM</div>
            </div>
            <div class="relay-box">
              <div class="relay-lbl">Restart interlock</div>
              <div class="relay-val" id="rLatch">Armed</div>
            </div>
          </div>
          <div class="btn-row" style="margin-top:16px;">
            <button class="primary" onclick="resetGate()">Reset interlock</button>
            <button id="latchBtn" onclick="toggleLatch()">Latch: on</button>
            <button class="danger-btn" onclick="triggerChaos()">Inject vision crash</button>
          </div>
        </div>
      </div>

      <div class="panel">
        <div class="panel-header">
          <span class="panel-title">Camera source</span>
          <span class="panel-meta">TCP 9877 &rarr; shared memory</span>
        </div>
        <div class="panel-body">
          <input type="file" id="videoInput" accept="video/*,.bin" style="display:none" onchange="uploadVideo(this.files[0])">
          <div class="dropzone" id="dropzone" onclick="document.getElementById('videoInput').click()">
            <div class="dropzone-title" id="uploadTitle">Drop a video (.mp4, .mov) or click to choose</div>
            <div class="dropzone-sub">Converted to 320&times;240 grayscale and streamed into the gate&rsquo;s shared memory</div>
          </div>
          <div class="feed-actions">
            <button onclick="useSynthetic()">Synthetic feed</button>
            <button type="button" onclick="startSimFeed()">Start simulation</button>
            <button type="button" onclick="loadSampleRealVideo()">Sample video</button>
          </div>
        </div>
      </div>
    </div>
  </section>

  <section class="panel">
    <div class="panel-header">
      <div style="display:flex; align-items:baseline; gap:12px;">
        <span class="panel-title">Event log</span>
        <span class="panel-meta" id="logCount">0 events</span>
      </div>
      <div class="filters">
        <button class="filter-btn active" onclick="setFilter('ALL', this)">All</button>
        <button class="filter-btn" onclick="setFilter('OK', this)">Running</button>
        <button class="filter-btn" onclick="setFilter('WARN', this)">Warnings</button>
        <button class="filter-btn" onclick="setFilter('DANGER', this)">Stops</button>
        <button class="filter-btn" onclick="clearLogs()">Clear</button>
      </div>
    </div>
    <div class="console-box" id="consoleBox"></div>
  </section>

  <section class="panel" id="verifyPanel">
    <div class="panel-header">
      <div style="display:flex; align-items:baseline; gap:12px;">
        <span class="panel-title">Fault verification</span>
        <span class="panel-meta" id="vfMeta">Not run</span>
      </div>
      <button id="vfRun" class="primary" style="flex:none" onclick="runFaultMatrix()">Run fault matrix</button>
    </div>
    <div class="vf-line" id="vfMonitor">Invariant monitor waiting for telemetry</div>
    <div id="vfBody"><div class="vf-empty">Injects five faults into the live node and checks that the output drops inside a time budget, stays off with no reset, and only returns after a deliberate reset. Needs a build with test hooks.</div></div>
    <div class="vf-foot" id="vfFoot" hidden>
      <span id="vfNote">Times are measured from this host, so they are upper bounds.</span>
      <a href="/api/verify/report.md" download>Download report (.md)</a>
    </div>
  </section>

  <section>
    <div class="section-head">
      <h2>Processes</h2>
      <span class="panel-meta">Highest priority first &middot; SCHED_FIFO</span>
    </div>
    <div class="topo-grid">
      <div class="topo-node">
        <div class="topo-prio">Priority 25</div>
        <div class="topo-name">safety_gate</div>
        <div class="topo-desc">Output relay, 5 ms watchdog, latched faults</div>
      </div>
      <div class="topo-node">
        <div class="topo-prio">Priority 20</div>
        <div class="topo-name">supervisor</div>
        <div class="topo-desc">Respawns a crashed or hung vision worker</div>
      </div>
      <div class="topo-node">
        <div class="topo-prio">Priority 15</div>
        <div class="topo-name">cam_feed</div>
        <div class="topo-desc">30 fps frame producer into shared memory</div>
      </div>
      <div class="topo-node">
        <div class="topo-prio">Priority 10</div>
        <div class="topo-name">vision_worker</div>
        <div class="topo-desc">Background model, blob tracking, zone clearance</div>
      </div>
      <div class="topo-node">
        <div class="topo-prio">Priority 5</div>
        <div class="topo-name">telemetry_bridge</div>
        <div class="topo-desc">Status, commands and frame stream for this page</div>
      </div>
    </div>
  </section>
</main>
<script>
const camCanvas = document.getElementById('camCanvas');
const ctx = camCanvas.getContext('2d');
const offCanvas = document.createElement('canvas');
const offCtx = offCanvas.getContext('2d');

const pressCanvas = document.getElementById('pressCanvas');
const pctx = pressCanvas.getContext('2d');
const consoleBox = document.getElementById('consoleBox');

const WARN_CLEARANCE_PX = 45.0;
let logFilter = 'ALL';
let logs = [];
let lastFrameLogged = -1;
let lastSeverity = '';
let lastHeartbeatMs = 0;
let connected = false;

let polyPts = [
  { x: 0.50, y: 0.20 },
  { x: 0.92, y: 0.20 },
  { x: 0.92, y: 0.85 },
  { x: 0.50, y: 0.85 }
];
let dragIdx = -1;
let hoverIdx = -1;
let isDragging = false;

let telem = null;
let latestFrameImg = null;
let pressPhase = 0;

function tsNow() {
  const d = new Date();
  return d.toTimeString().split(' ')[0] + '.' + String(d.getMilliseconds()).padStart(3, '0');
}

function pushLog(level, tag, msg) {
  logs.push({ ts: tsNow(), level, tag, msg });
  if (logs.length > 200) logs.shift();
  document.getElementById('logCount').innerText = logs.length + ' events';
  if (logFilter !== 'ALL' && logFilter !== level) return;
  appendLogDom(logs[logs.length - 1]);
}

function appendLogDom(entry) {
  const cls = entry.level === 'OK' ? 'log-ok' : (entry.level === 'WARN' ? 'log-warn' : 'log-danger');
  const row = document.createElement('div');
  row.className = 'log-line ' + cls;
  row.innerHTML = `<span class="log-ts">${entry.ts}</span><span class="log-tag">[${entry.tag}]</span><span>${entry.msg}</span>`;
  consoleBox.appendChild(row);
  while (consoleBox.children.length > 200) consoleBox.removeChild(consoleBox.firstChild);
  consoleBox.scrollTop = consoleBox.scrollHeight;
}

function setFilter(f, btn) {
  logFilter = f;
  document.querySelectorAll('.filter-btn').forEach(b => b.classList.remove('active'));
  btn.classList.add('active');
  consoleBox.innerHTML = '';
  logs.filter(l => f === 'ALL' || l.level === f).forEach(appendLogDom);
}

function clearLogs() {
  logs = [];
  consoleBox.innerHTML = '';
  document.getElementById('logCount').innerText = '0 events';
}

function getNormCoords(e) {
  const rect = camCanvas.getBoundingClientRect();
  return {
    x: Math.max(0.02, Math.min(0.98, (e.clientX - rect.left) / rect.width)),
    y: Math.max(0.02, Math.min(0.98, (e.clientY - rect.top) / rect.height))
  };
}

camCanvas.addEventListener('mousedown', e => {
  const p = getNormCoords(e);
  for (let i = 0; i < polyPts.length; i++) {
    if (Math.hypot(polyPts[i].x - p.x, polyPts[i].y - p.y) < 0.035) {
      dragIdx = i;
      isDragging = true;
      return;
    }
  }
});

camCanvas.addEventListener('mousemove', e => {
  const p = getNormCoords(e);
  if (isDragging && dragIdx >= 0) {
    polyPts[dragIdx] = p;
    return;
  }
  hoverIdx = -1;
  for (let i = 0; i < polyPts.length; i++) {
    if (Math.hypot(polyPts[i].x - p.x, polyPts[i].y - p.y) < 0.035) {
      hoverIdx = i;
      break;
    }
  }
  camCanvas.style.cursor = hoverIdx >= 0 ? 'grab' : 'crosshair';
});

window.addEventListener('mouseup', () => {
  if (isDragging) {
    isDragging = false;
    dragIdx = -1;
    sendPolygonToQnx();
  }
});

camCanvas.addEventListener('dblclick', e => {
  if (polyPts.length >= 8) return;
  const p = getNormCoords(e);
  let bestEdge = 0, bestD = 999;
  for (let i = 0; i < polyPts.length; i++) {
    const a = polyPts[i], b = polyPts[(i + 1) % polyPts.length];
    const mx = (a.x + b.x) * 0.5, my = (a.y + b.y) * 0.5;
    const d = Math.hypot(mx - p.x, my - p.y);
    if (d < bestD) { bestD = d; bestEdge = i + 1; }
  }
  polyPts.splice(bestEdge, 0, p);
  sendPolygonToQnx();
});

function presetPoly(kind) {
  if (kind === 'right') {
    polyPts = [{x:0.50,y:0.20},{x:0.92,y:0.20},{x:0.92,y:0.85},{x:0.50,y:0.85}];
  } else if (kind === 'trap') {
    polyPts = [{x:0.54,y:0.18},{x:0.90,y:0.28},{x:0.94,y:0.86},{x:0.46,y:0.78}];
  } else if (kind === 'lshape') {
    polyPts = [{x:0.55,y:0.15},{x:0.92,y:0.15},{x:0.92,y:0.88},{x:0.42,y:0.88},{x:0.42,y:0.55},{x:0.55,y:0.55}];
  }
  sendPolygonToQnx();
}

async function sendPolygonToQnx() {
  if (READ_ONLY) return;
  await fetch('/api/zone', { method: 'POST', body: JSON.stringify({ pts: polyPts }) });
  pushLog('WARN', 'DEVCTL', `Zone updated: ${polyPts.length}-point polygon sent to the gate`);
}

let latchStateLocal = 1;
let READ_ONLY = false;
let actionInFlight = false;

async function resetGate() {
  if (actionInFlight || READ_ONLY) return;
  actionInFlight = true;
  try {
    const res = await fetch('/api/reset', { method: 'POST' });
    const out = await res.json().catch(() => ({ accepted: false, reason: 'request refused' }));
    await pollTelemetry();
    if (out.accepted) {
      pushLog('OK', 'DEVCTL', 'Reset accepted -> output 24.0 V, running');
    } else {
      pushLog('DANGER', 'DEVCTL', 'Reset refused: ' + (out.reason || 'unknown') + ' -> output stays 0 V');
    }
  } finally {
    actionInFlight = false;
  }
}

async function toggleLatch() {
  if (actionInFlight) return;
  actionInFlight = true;
  try {
    if (!(telem && telem.test_hooks)) {
      pushLog('WARN', 'DEVCTL', 'Latch is locked on (restart interlock); it can only be changed in a test build');
      return;
    }
    const cur = (telem && typeof telem.latch_enabled === 'number') ? telem.latch_enabled : latchStateLocal;
    const next = cur ? 0 : 1;
    latchStateLocal = next;
    document.getElementById('latchBtn').innerText = 'Latch: ' + (next ? 'on' : 'off');
    await fetch('/api/latch', { method: 'POST', body: JSON.stringify({ enabled: next }) });
    await pollTelemetry();
    pushLog('WARN', 'DEVCTL', `Latch ${next ? 'enabled' : 'disabled'}`);
  } finally {
    actionInFlight = false;
  }
}

async function triggerChaos() {
  if (actionInFlight) return;
  actionInFlight = true;
  try {
    pushLog('DANGER', 'CHAOS', 'Killing vision_worker to test the 150 ms watchdog and the supervisor respawn');
    await fetch('/api/chaos', { method: 'POST' });
    setTimeout(pollTelemetry, 60);
  } finally {
    actionInFlight = false;
  }
}

const dz = document.getElementById('dropzone');
dz.addEventListener('dragover', e => { e.preventDefault(); dz.classList.add('dragover'); });
dz.addEventListener('dragleave', () => dz.classList.remove('dragover'));
dz.addEventListener('drop', e => {
  e.preventDefault(); dz.classList.remove('dragover');
  if (e.dataTransfer.files.length) uploadVideo(e.dataTransfer.files[0]);
});

async function uploadVideo(file) {
  if (!file) return;
  const title = document.getElementById('uploadTitle');
  title.innerText = 'Streaming ' + file.name + '\u2026';
  pushLog('WARN', 'INGEST', `Decoding "${file.name}" to 320x240 grayscale -> /dev/shmem/workcell_cam`);
  try {
    const res = await fetch('/api/upload-video', {
      method: 'POST',
      headers: { 'X-Filename': encodeURIComponent(file.name) },
      body: file
    });
    const out = await res.json();
    if (out.ok) {
      title.innerText = 'Active: ' + file.name + ' (' + out.frames + ' frames)';
      document.getElementById('mSource').innerText = file.name;
      pushLog('OK', 'CAM_FEED', `Hot-swapped /dev/shmem/workcell_cam -> ${file.name} (${out.frames} frames @ 30 FPS)`);
      pushLog('WARN', 'DEVCTL', 'Stream changed: the machine stays stopped while the new background is learned. Keep the zone clear, then press Reset.');
    } else {
      title.innerText = 'Upload failed \u00b7 click to retry';
      pushLog('DANGER', 'INGEST', out.error || 'Video decode error');
    }
  } catch (err) {
    pushLog('DANGER', 'INGEST', 'Upload error: ' + err);
  }
}

async function useSynthetic() {
  await fetch('/api/use-synthetic', { method: 'POST' });
  document.getElementById('uploadTitle').innerText = 'Drop a video (.mp4, .mov) or click to choose';
  document.getElementById('mSource').innerText = 'Synthetic stream';
  pushLog('WARN', 'CAM_FEED', 'Switched /dev/shmem/workcell_cam back to synthetic workcell stream');
  pushLog('WARN', 'DEVCTL', 'Stream changed: the machine stays stopped while the new background is learned. Keep the zone clear, then press Reset.');
}

const FAULT_NAMES = {
  0: 'none', 1: 'power-up interlock (reset required)', 2: 'intrusion', 3: 'vision heartbeat lost',
  4: 'stale camera frame', 5: 'invalid vision report', 6: 'invalid zone polygon', 7: 'vision/gate zone mismatch',
  8: 'learning background - keep the zone clear'
};
const RESET_REASON = {
  0: 'ok', 1: 'no fresh vision heartbeat', 2: 'hazard still present', 3: 'settling (scene must stay clear)', 4: 'invalid zone'
};

// A single missed poll (busy link, tunnel hiccup) is shown as STALE. Only a sustained gap is COMMS LOST.
// The gate fails safe on its own within ~150 ms, so this delay only affects what the operator SEES.
const LINK_LOST_MS = 1200;
let lastGoodTelemetryMs = Date.now();

function onTelemetryMiss() {
  if (Date.now() - lastGoodTelemetryMs > LINK_LOST_MS) { showLinkLost(); return; }
  const t = document.getElementById('stateText');
  if (t && !t.innerText.includes('stale')) t.innerText += ' \u00b7 stale data';
}

// Telemetry is gone: never keep showing the last good "24 V / running". Unknown means STOPPED.
function showLinkLost() {
  telem = null;
  if (connected) {
    connected = false;
    pushLog('DANGER', 'LINK', 'Telemetry lost - machine state unknown, assume stopped (the gate fails safe independently of this page)');
  }
  document.getElementById('stateBadge').className = 'status-pill WATCHDOG_FAULT';
  document.getElementById('stateText').innerText = 'No link \u00b7 state unknown';
  const o = document.getElementById('mOssd'); o.innerText = '\u2014 V'; o.style.color = 'var(--danger)';
  document.getElementById('mBrake').innerText = 'No link \u00b7 assume brake engaged';
  document.getElementById('hbText').innerText = '\u2014';
  const r = document.getElementById('rOssd'); r.innerText = '\u2014 / \u2014'; r.style.color = 'var(--danger)';
  document.getElementById('rRpm').innerText = 'Unknown';
  document.getElementById('pressMode').innerText = 'No link';
}

async function pollTelemetry() {
  try {
    const res = await fetch('/api/telemetry');
    const d = await res.json();
    if (!d.ok) { onTelemetryMiss(); return; }
    lastGoodTelemetryMs = Date.now();
    telem = d;
    renderInvariant(d.inv);
    if (!connected) {
      connected = true;
      pushLog('OK', 'LINK', 'Connected to /dev/safety_gate');
    }

    if (!isDragging && d.pts && d.pts.length >= 3) {
      polyPts = d.pts;
    }

    const isProx = (d.state === 0 && d.bbox[2] > 0 && d.dist_px <= WARN_CLEARANCE_PX);
    const badge = document.getElementById('stateBadge');
    badge.className = 'status-pill ' + (
      d.state === 2 ? 'WATCHDOG_FAULT' :
      d.state === 1 ? 'INTRUSION_HALT' :
      isProx ? 'WARN_SLS' : 'SAFE_RUN'
    );
    document.getElementById('stateText').innerText =
      d.state === 2 ? ('Fault \u00b7 outputs off (' + (FAULT_NAMES[d.fault_reason] || 'unknown') + ')') :
      d.state === 1 ? (d.latched ? 'Stopped \u00b7 intrusion, latched' : 'Stopped \u00b7 intrusion') :
      isProx ? 'Warning \u00b7 reduced speed' : 'Running \u00b7 curtain clear';

    const voltStr = (d.ossd_mv / 1000).toFixed(1) + ' V DC';
    document.getElementById('hbText').innerText = (d.heartbeat_age_ms > 60000) ? '\u2014' : d.heartbeat_age_ms + ' ms';
    const mOssd = document.getElementById('mOssd');
    mOssd.innerText = voltStr;
    mOssd.style.color = d.ossd_mv > 0 ? 'var(--ok)' : 'var(--danger)';
    document.getElementById('mBrake').innerText = d.ossd_mv > 0 ? 'Brake released' : 'Brake engaged, locked';

    document.getElementById('mLatency').innerText = d.latency_us + ' \u00b5s';
    document.getElementById('mTripLat').innerText = d.last_trip_us > 0 ? `Last trip: ${d.last_trip_us} \u00b5s` : 'Last trip: none';
    document.getElementById('mDist').innerText = d.dist_px >= 900 ? 'Clear' : d.dist_px.toFixed(1) + ' px';
    document.getElementById('mFrame').innerText = '#' + d.frame_id;
    document.getElementById('mTrips').innerText = 'Trips: ' + d.trip_count + (d.cam_age_ms > 500 ? ' \u00b7 camera stalled ' + d.cam_age_ms + ' ms' : '');

    document.getElementById('rOssd').innerText = d.ossd_mv > 0 ? '24.0 V / 24.0 V' : '0.0 V / 0.0 V';
    document.getElementById('rOssd').style.color = d.ossd_mv > 0 ? 'var(--ok)' : 'var(--danger)';
    document.getElementById('rRpm').innerText = d.ossd_mv === 0 ? '0 SPM \u00b7 halted' : (isProx ? '30 SPM \u00b7 reduced' : '120 SPM');
    document.getElementById('rRpm').style.color = d.ossd_mv === 0 ? 'var(--danger)' : (isProx ? 'var(--warn)' : 'var(--ok)');
    document.getElementById('rLatch').innerText = d.latch_enabled ? (d.latched ? (d.reset_ready ? 'Tripped \u00b7 reset ready' : 'Tripped \u00b7 ' + (d.last_reset_result ? (RESET_REASON[d.last_reset_result] || 'waiting') : 'waiting') + ' (' + d.clear_streak + ' clear)') : 'Armed') : 'Auto-reset (test build)';
    document.getElementById('latchBtn').innerText = 'Latch: ' + (d.latch_enabled ? 'on' : 'off');
    document.getElementById('pressMode').innerText = d.ossd_mv === 0 ? 'Brake locked' : (isProx ? 'Reduced speed 25%' : 'Nominal 100%');

    const severity = (d.state === 2 || d.state === 1) ? 'DANGER' : (isProx ? 'WARN' : 'OK');
    const nowMs = Date.now();
    if (d.frame_id !== lastFrameLogged && (severity !== lastSeverity || (nowMs - lastHeartbeatMs >= 1000))) {
      lastFrameLogged = d.frame_id;
      lastSeverity = severity;
      lastHeartbeatMs = nowMs;

      if (d.state === 2) {
        pushLog('DANGER', 'FAULT', `${FAULT_NAMES[d.fault_reason] || 'fault'} -> output 0 V, brake locked`);
      } else if (d.state === 1) {
        pushLog('DANGER', 'E-STOP', `Intrusion at frame #${d.frame_id} \u00b7 clearance 0.0 px \u00b7 latency ${d.latency_us} \u00b5s -> output 0 V`);
      } else if (isProx) {
        pushLog('WARN', 'SLS-WARN', `Operator ${d.dist_px.toFixed(1)} px from the zone -> press reduced to 25% speed`);
      } else {
        const clr = d.dist_px >= 900 ? 'zone clear' : `clearance ${d.dist_px.toFixed(1)} px`;
        pushLog('OK', 'OK', `Curtain clear (${clr}) \u00b7 output 24.0 V \u00b7 press 120 SPM \u00b7 latency ${d.latency_us} \u00b5s`);
      }
    }
  } catch (e) { onTelemetryMiss(); }
}

let lastFrameFid = -1;
async function pollFrame() {
  try {
    const res = await fetch('/api/frame?since=' + lastFrameFid);
    const f = await res.json();
    if (!f.ok) { latestFrameImg = null; lastFrameFid = -1; return; }   // never leave a frozen picture looking live
    if (f.unchanged) return;
    const img = new Image();
    await new Promise((resolve, reject) => { img.onload = resolve; img.onerror = reject; img.src = 'data:image/png;base64,' + f.png_b64; });
    latestFrameImg = img;
    lastFrameFid = f.fid;
  } catch (e) {}
}

function renderLoop() {
  const W = camCanvas.width, H = camCanvas.height;
  ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = '#0f0f10';
  ctx.fillRect(0, 0, W, H);

  if (latestFrameImg) {
    ctx.imageSmoothingEnabled = true;
    ctx.drawImage(latestFrameImg, 0, 0, W, H);
  }

  const st = telem ? telem.state : 2;
  const isProx = (telem && st === 0 && telem.bbox[2] > 0 && telem.dist_px <= WARN_CLEARANCE_PX);
  const zoneColor = (st === 1 || st === 2) ? '#e5484d' : (isProx ? '#e5a437' : '#4cc38a');
  const zoneFill  = (st === 1 || st === 2) ? 'rgba(229, 72, 77, 0.20)' : (isProx ? 'rgba(229, 164, 55, 0.14)' : 'rgba(76, 195, 138, 0.09)');

  if (polyPts.length >= 3) {
    ctx.save();
    ctx.beginPath();
    polyPts.forEach((pt, idx) => {
      const px = pt.x * W, py = pt.y * H;
      if (idx === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    });
    ctx.closePath();
    ctx.fillStyle = zoneFill;
    ctx.fill();


    ctx.strokeStyle = zoneColor;
    ctx.lineWidth = 1.5;
    ctx.stroke();

    polyPts.forEach((pt, idx) => {
      const px = pt.x * W, py = pt.y * H;
      ctx.beginPath();
      ctx.arc(px, py, (idx === hoverIdx || idx === dragIdx) ? 6.5 : 4.5, 0, Math.PI * 2);
      ctx.fillStyle = '#0f0f10';
      ctx.fill();
      ctx.lineWidth = 1.5;
      ctx.strokeStyle = zoneColor;
      ctx.stroke();
    });
    ctx.restore();
  }

  if (telem && telem.bbox[2] > 0 && telem.bbox[3] > 0 && telem.frame_w > 0) {
    const sx = W / telem.frame_w, sy = H / telem.frame_h;
    const bx = telem.bbox[0] * sx, by = telem.bbox[1] * sy;
    const bw = telem.bbox[2] * sx, bh = telem.bbox[3] * sy;
    const boxColor = (st === 1) ? '#e5484d' : (isProx ? '#e5a437' : '#5bb5e8');

    ctx.strokeStyle = boxColor;
    ctx.lineWidth = 1.5;
    ctx.strokeRect(bx, by, bw, bh);

    ctx.font = '500 12px "Cascadia Mono", ui-monospace, monospace';
    const lbl = st === 1 ? 'Intrusion \u00b7 0.0 px' : `Tracked \u00b7 ${telem.dist_px.toFixed(1)} px`;
    const lw = ctx.measureText(lbl).width + 12, ly = Math.max(20, by - 6);
    ctx.fillStyle = 'rgba(15, 15, 16, 0.82)';
    ctx.fillRect(bx, ly - 15, lw, 20);
    ctx.fillStyle = boxColor;
    ctx.fillText(lbl, bx + 6, ly);
  }

  drawServoPressTwin(st, isProx);
  requestAnimationFrame(renderLoop);
}

function drawServoPressTwin(st, isProx) {
  const W = pressCanvas.width, H = pressCanvas.height;
  pctx.clearRect(0, 0, W, H);
  pctx.fillStyle = '#0f0f10';
  pctx.fillRect(0, 0, W, H);

  const running = (telem && telem.ossd_mv > 0);
  if (running) {
    pressPhase += isProx ? 0.025 : 0.095;
  }
  const stroke = (Math.sin(pressPhase) + 1) * 0.5;
  const ramY = 36 + stroke * 68;
  const accent = !running ? '#e5484d' : (isProx ? '#e5a437' : '#4cc38a');

  pctx.fillStyle = accent;
  pctx.fillRect(0, 0, W, 3);

  pctx.strokeStyle = '#3a3a3d';
  pctx.lineWidth = 1.5;
  pctx.strokeRect(120, 18, 240, 18);
  pctx.strokeRect(120, 152, 240, 22);
  pctx.strokeStyle = '#2c2c2f';
  pctx.strokeRect(136, 36, 12, 116);
  pctx.strokeRect(332, 36, 12, 116);

  pctx.fillStyle = !running ? 'rgba(229,72,77,0.20)' : (isProx ? 'rgba(229,164,55,0.16)' : 'rgba(76,195,138,0.16)');
  pctx.strokeStyle = accent;
  pctx.lineWidth = 1.5;
  pctx.fillRect(160, ramY, 160, 26);
  pctx.strokeRect(160, ramY, 160, 26);

  pctx.beginPath();
  pctx.moveTo(240, 36);
  pctx.lineTo(240, ramY);
  pctx.stroke();

  const partX = 160 + ((pressPhase * 28) % 140);
  pctx.fillStyle = '#4a4a4e';
  pctx.fillRect(partX, 142, 24, 10);

  pctx.fillStyle = accent;
  pctx.fillRect(102, 42, 5, 104);
  pctx.fillRect(373, 42, 5, 104);

  pctx.strokeStyle = !running ? 'rgba(229,72,77,0.45)' : (isProx ? 'rgba(229,164,55,0.40)' : 'rgba(76,195,138,0.35)');
  pctx.lineWidth = 1;
  for (let y = 48; y <= 140; y += 15) {
    pctx.beginPath();
    pctx.moveTo(107, y);
    pctx.lineTo(373, y);
    pctx.stroke();
  }

  pctx.fillStyle = accent;
  pctx.font = '500 12px "Cascadia Mono", ui-monospace, monospace';
  const statusMsg = !running
    ? (st === 2 ? 'Stopped \u00b7 watchdog cutoff, brake locked' : 'Stopped \u00b7 curtain tripped (0 V)')
    : (isProx ? 'Reduced speed (25%)' : 'Running \u00b7 curtain clear');
  pctx.fillText(statusMsg, 14, H - 10);
}

async function telemetryLoop() {
  const t0 = performance.now();
  await pollTelemetry();
  setTimeout(telemetryLoop, Math.max(60, performance.now() - t0));   // adapt to the link; never pile up requests
}

async function frameLoop() {
  const t0 = performance.now();
  await pollFrame();
  const took = performance.now() - t0;
  setTimeout(frameLoop, Math.max(80, took));   // never poll faster than the link can deliver frames
}

fetch('/api/mode').then(r => r.json()).then(m => {
  if (!m.read_only) return;
  READ_ONLY = true;
  document.querySelectorAll('button').forEach(b => { b.disabled = true; });
  const tag = document.createElement('div');
  tag.className = 'view-only';
  tag.textContent = 'View only';
  document.body.appendChild(tag);
}).catch(() => {});
telemetryLoop();
frameLoop();

// ---- Fault verification panel -------------------------------------------------------------------------------
let vfLastViol = 0, vfRunning = false;
const esc = v => String(v).replace(/[&<>"]/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));
const vfMs = v => (v === null || v === undefined) ? '\u2013' : v + ' ms';

function renderInvariant(inv) {
  const el = document.getElementById('vfMonitor');
  if (!inv) return;
  const bad = inv.violations > 0;
  el.innerHTML = '<span>Independent invariant monitor</span>' +
    '<span><b>' + inv.samples.toLocaleString() + '</b> samples</span>' +
    '<span class="' + (bad ? 'bad' : '') + '"><b>' + inv.violations + '</b> violations</span>' +
    (bad && inv.last ? '<span class="bad">' + esc(inv.last.code) + ' ' + esc(inv.last.msg || '') + '</span>' : '');
  if (inv.violations > vfLastViol) {
    pushLog('DANGER', 'MONITOR', 'Invariant violated: ' + esc(inv.last ? (inv.last.code + ' ' + (inv.last.msg || '')) : ''));
  }
  vfLastViol = inv.violations;
}

function renderVerify(s) {
  const body = document.getElementById('vfBody'), meta = document.getElementById('vfMeta');
  const run = document.getElementById('vfRun');
  vfRunning = !!s.running;
  run.disabled = READ_ONLY || vfRunning;
  run.textContent = vfRunning ? 'Running' : 'Run fault matrix';
  if (s.error && !s.running) {
    meta.textContent = 'Could not run';
    body.innerHTML = '<div class="vf-empty">' + esc(s.error) + '</div>';
    document.getElementById('vfFoot').hidden = true;
    return;
  }
  if (!s.rows.length && !s.running) return;
  const rep = s.report;
  meta.textContent = s.running ? (s.phase || 'Running') : (rep ? (rep.passed ? 'All faults handled' : 'Failed') + ' \u00b7 ' + (rep.generated_utc || '') : '');
  let h = '<table class="vf-table"><thead><tr><th>Fault</th><th>Result</th><th class="num">Off in</th><th class="num">Budget</th><th>Held off</th><th class="num">Recovered</th></tr></thead><tbody>';
  s.rows.forEach(r => {
    const cls = r.passed ? 'pass' : 'fail';
    h += '<tr><td>' + esc(r.title) + '<span class="sub">' + esc(r.how) + (r.passed ? '' : ' \u00b7 ' + esc((r.notes || []).join('; '))) + '</span></td>' +
      '<td><span class="vf-res ' + cls + '">' + (r.passed ? 'Pass' : 'Fail') + '</span></td>' +
      '<td class="num">' + vfMs(r.off_ms) + '</td><td class="num">' + r.budget_ms + ' ms</td>' +
      '<td>' + (r.held_off === null ? '\u2013' : (r.held_off ? 'Yes' : 'No')) + '</td>' +
      '<td class="num">' + vfMs(r.recover_ms) + '</td></tr>';
  });
  if (s.running && s.current) {
    h += '<tr><td>' + esc(s.current) + '<span class="sub">' + esc(s.phase || '') + '</span></td><td><span class="vf-res run">Running</span></td><td></td><td></td><td></td><td></td></tr>';
  }
  body.innerHTML = h + '</tbody></table>';
  document.getElementById('vfFoot').hidden = !rep;
}

async function pollVerify() {
  try {
    const r = await fetch('/api/verify/status');
    renderVerify(await r.json());
  } catch (e) { /* node or dashboard briefly away */ }
  setTimeout(pollVerify, vfRunning ? 800 : 2000);
}

async function runFaultMatrix() {
  if (READ_ONLY || vfRunning) return;
  vfRunning = true;
  document.getElementById('vfRun').disabled = true;
  pushLog('WARN', 'VERIFY', 'Fault matrix started: the output will drop several times');
  try {
    const r = await fetch('/api/verify/start', { method: 'POST' });
    const d = await r.json();
    if (!d.ok) pushLog('WARN', 'VERIFY', esc(d.message || d.error || 'Could not start'));
  } catch (e) { pushLog('WARN', 'VERIFY', 'Could not reach the dashboard'); }
}

pollVerify();
requestAnimationFrame(renderLoop);

async function startSimFeed() {
  await fetch('/api/use-synthetic', { method: 'POST' });
  pushLog('OK', 'CAM_FEED', 'Started synthetic workcell - the machine stays stopped while the background is learned (keep the zone clear)');
  // The gate refuses a reset until the background is trusted and the scene has stayed clear; retry until it accepts.
  let reason = '';
  for (let i = 0; i < 25; i++) {
    await new Promise(r => setTimeout(r, 800));
    try {
      const res = await fetch('/api/reset', { method: 'POST' });
      const out = await res.json();
      if (out.accepted) { await pollTelemetry(); pushLog('OK', 'DEVCTL', 'Reset accepted -> output 24.0 V, running'); return; }
      reason = out.reason || out.error || '';
      if (res.status === 403) break;
    } catch (e) { reason = 'no response'; }
  }
  pushLog('DANGER', 'DEVCTL', 'Reset still refused: ' + reason + ' -> output stays 0 V (press Reset when the zone is clear)');
}

async function loadSampleRealVideo() {
  pushLog('WARN', 'INGEST', 'Loading sample real video from disk...');
  const r = await fetch('/api/load-sample', { method: 'POST' });
  const j = await r.json();
  if (j.ok) {
    pushLog('OK', 'INGEST', `Loaded ${j.filename} (${j.frames} frames) -> /dev/shmem/workcell_cam`);
    pushLog('WARN', 'DEVCTL', 'Stream changed: the machine stays stopped while the new background is learned. Keep the zone clear, then press Reset.');
  } else {
    pushLog('DANGER', 'INGEST', j.error || 'Failed to load sample video');
  }
}

</script>
</body>
</html>
"""

class FrameClient:
    def __init__(self, host, port):
        self.host = host
        self.port = port
        self.sock = None
        self.lock = threading.Lock()
        self.last_frame = None
        self.last_frame_t = 0.0

    def get_frame(self):
        with self.lock:
            try:
                if self.sock is None:
                    self.sock = socket.create_connection((self.host, self.port), timeout=0.5)
                    self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.sock.sendall(b"FRAM")
                hdr = self._recv_exact(16)
                magic, w, h, fid = struct.unpack("<IIII", hdr)
                if magic != FRAME_MAGIC or w == 0 or h == 0:
                    raise RuntimeError("Bad frame header")
                px = self._recv_exact(w * h)
                self.last_frame = (w, h, fid, px)
                self.last_frame_t = time.monotonic()
            except (OSError, ConnectionError, RuntimeError, struct.error):
                if self.sock:
                    try:
                        self.sock.close()
                    except OSError:
                        pass
                    self.sock = None
            # A frozen picture must never look live: expire old frames.
            if self.last_frame and time.monotonic() - self.last_frame_t > FRAME_MAX_AGE_S:
                self.last_frame = None
            return self.last_frame

    def _recv_exact(self, n):
        chunks = []
        got = 0
        while got < n:
            part = self.sock.recv(n - got)
            if not part:
                raise ConnectionError("EOF")
            chunks.append(part)
            got += len(part)
        return b"".join(chunks)


class QnxIO:
    """What the verification run needs from the node: poll it, send it commands, swap its video source."""
    clock = staticmethod(time.monotonic)
    sleep = staticmethod(time.sleep)

    def __init__(self, ip, telemetry_port, ingest_port):
        self.ip, self.telemetry_port, self.ingest_port = ip, telemetry_port, ingest_port

    def poll(self, timeout=0.25):
        return poll_telemetry(self.ip, self.telemetry_port, timeout)

    def send(self, data):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.sendto(data, (self.ip, self.telemetry_port))

    def reset(self):
        self.send(b"RESET")

    def use_synthetic(self):
        push_frames_to_qnx(self.ip, self.ingest_port, 320, 240, 0, b"")

    def use_clip(self):
        # Eight identical empty-scene frames. A real clip (n > 0) always bumps the stream epoch.
        w, h, n = 320, 240, 8
        frame = bytes(150 + (y * 40) // h for y in range(h) for _ in range(w))
        push_frames_to_qnx(self.ip, self.ingest_port, w, h, n, frame * n)


def save_report(report):
    try:
        REPORT_JSON.write_text(json.dumps(report, indent=2), encoding="utf-8")
        REPORT_MD.write_text(verify.report_markdown(report), encoding="utf-8")
    except OSError:
        pass


def load_report():
    try:
        return json.loads(REPORT_JSON.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


class LiveCache:
    """Polls the QNX node ONCE (one status stream, one frame stream) and serves every browser from memory.

    Without this, each open browser tab hit the VM with ~22 status polls and ~22 full-frame fetches per second,
    so a few viewers (or a laggy tunnel with retries) starved the VM and tripped the watchdog. Viewer count no
    longer changes the load on the safety node; with no viewers it drops to a slow heartbeat poll."""
    TELEMETRY_PERIOD_S = 0.05
    TELEMETRY_IDLE_PERIOD_S = 0.5
    FRAME_PERIOD_S = 0.1
    IDLE_AFTER_S = 5.0
    TELEMETRY_MAX_AGE_S = 1.0

    def __init__(self, qnx_ip, telemetry_port, frame_client):
        self.qnx_ip, self.telemetry_port, self.frame_client = qnx_ip, telemetry_port, frame_client
        self.lock = threading.Lock()
        self.telemetry, self.telemetry_t = None, 0.0
        self.frame, self.frame_t = None, 0.0
        self.last_viewer = time.monotonic()
        self.telemetry_polls = 0
        self.monitor = verify.InvariantMonitor()      # independent observer: sees every status packet we receive
        self._started = False

    def touch(self):
        self.last_viewer = time.monotonic()

    def _idle(self):
        return time.monotonic() - self.last_viewer > self.IDLE_AFTER_S

    def start(self):
        if self._started:
            return
        self._started = True
        threading.Thread(target=self._telemetry_loop, daemon=True).start()
        threading.Thread(target=self._frame_loop, daemon=True).start()

    def _telemetry_loop(self):
        while True:
            t0 = time.monotonic()
            t = poll_telemetry(self.qnx_ip, self.telemetry_port)
            self.telemetry_polls += 1
            if t:
                self.monitor.observe(t)
                with self.lock:
                    self.telemetry, self.telemetry_t = t, time.monotonic()
            period = self.TELEMETRY_IDLE_PERIOD_S if self._idle() else self.TELEMETRY_PERIOD_S
            time.sleep(max(0.005, period - (time.monotonic() - t0)))

    def _frame_loop(self):
        last_fid = None
        while True:
            t0 = time.monotonic()
            if self._idle():
                time.sleep(0.25)
                continue
            fr = self.frame_client.get_frame()
            if fr and fr[2] != last_fid:
                w, h, fid, px = fr
                png = base64.b64encode(encode_png_gray(w, h, px)).decode("ascii")
                with self.lock:
                    self.frame, self.frame_t = {"w": w, "h": h, "fid": fid, "png_b64": png}, time.monotonic()
                last_fid = fid
            elif not fr:
                with self.lock:
                    self.frame = None
            time.sleep(max(0.005, self.FRAME_PERIOD_S - (time.monotonic() - t0)))

    def get_telemetry(self):
        with self.lock:
            t, age = self.telemetry, time.monotonic() - self.telemetry_t
        if not t or age > self.TELEMETRY_MAX_AGE_S:
            return None
        return dict(t, server_age_ms=int(age * 1000), inv=self.monitor.summary())

    def get_frame(self, since=None):
        with self.lock:
            f, age = self.frame, time.monotonic() - self.frame_t
        if not f or age > FRAME_MAX_AGE_S:
            return {"ok": False}          # never show a frozen picture as live
        if since is not None and since == f["fid"]:
            return {"ok": True, "unchanged": True, "fid": f["fid"]}
        return dict(f, ok=True)


def decode_video_to_gray_frames(raw_bytes, filename, w=320, h=240, max_frames=450):
    if filename.lower().endswith(".bin") and len(raw_bytes) >= 12:
        bw, bh, n = struct.unpack("<III", raw_bytes[:12])
        if len(raw_bytes) == 12 + bw * bh * n:
            return bw, bh, n, raw_bytes[12:]

    fd, tmp_path = tempfile.mkstemp(suffix=os.path.splitext(filename)[1] or ".mp4")
    os.close(fd)
    try:
        with open(tmp_path, "wb") as f:
            f.write(raw_bytes)
        try:
            import cv2
            cap = cv2.VideoCapture(tmp_path)
            frames = []
            while len(frames) < max_frames:
                ok, frame = cap.read()
                if not ok:
                    break
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                resized = cv2.resize(gray, (w, h), interpolation=cv2.INTER_AREA)
                frames.append(resized.tobytes())
            cap.release()
            if frames:
                return w, h, len(frames), b"".join(frames)
        except ImportError:
            pass

        if shutil.which("ffmpeg"):
            cmd = [
                "ffmpeg", "-v", "error", "-i", tmp_path,
                "-vf", f"scale={w}:{h},format=gray",
                "-frames:v", str(max_frames),
                "-f", "rawvideo", "pipe:1"
            ]
            proc = subprocess.run(cmd, capture_output=True, check=False)
            frame_sz = w * h
            n = len(proc.stdout) // frame_sz
            if n > 0:
                return w, h, n, proc.stdout[: n * frame_sz]

        raise RuntimeError("Install OpenCV (pip install opencv-python) on Windows to decode .mp4/.mov clips.")
    finally:
        if os.path.exists(tmp_path):
            os.remove(tmp_path)

def push_frames_to_qnx(qnx_ip, ingest_port, w, h, nframes, pixel_blob):
    header = struct.pack("<IIII", CAM_INGEST_MAGIC, w, h, nframes)
    with socket.create_connection((qnx_ip, ingest_port), timeout=5.0) as s:
        s.sendall(header)
        if pixel_blob:
            s.sendall(pixel_blob)

class Handler(BaseHTTPRequestHandler):
    qnx_ip = "192.168.184.3"
    telemetry_port = 9876
    ingest_port = 9877
    frame_client = None
    cache = None

    def log_message(self, format, *args):
        pass

    def do_GET(self):
        if self.path == "/":
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(HTML_PAGE.encode("utf-8"))
        elif self.path.startswith("/api/frame"):
            self.cache.touch()
            q = parse_qs(urlparse(self.path).query)
            try:
                since = int(q["since"][0]) if "since" in q else None
            except ValueError:
                since = None
            self._json(self.cache.get_frame(since))
        elif self.path == "/api/telemetry":
            self.cache.touch()
            t = self.cache.get_telemetry()
            self._json(t if t else {"ok": False, "error": "no telemetry from QNX node"})
        elif self.path == "/api/mode":
            self._json({"read_only": bool(self.read_only)})
        elif self.path == "/api/verify/status":
            v = self.verifier
            s = v.status() if v else {"running": False, "phase": "", "current": None, "rows": [], "error": None, "report": None}
            if self.read_only or not s["report"]:
                saved = load_report()          # a view-only page shows the last run saved by the control page
                if saved and not s["running"]:
                    s = dict(s, report=saved, rows=saved["rows"], phase="done")
            self._json(s)
        elif self.path == "/api/verify/report.md":
            body = verify.report_markdown((self.verifier.status()["report"] if self.verifier else None) or load_report()).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/markdown; charset=utf-8")
            self.send_header("Content-Disposition", 'attachment; filename="verification_report.md"')
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            self.send_response(404)
            self.end_headers()

    verifier = None
    web_port = 8080
    allowed_hosts = {"localhost", "127.0.0.1"}   # hostnames only (a tunnel changes the port); add more with --allow-host
    read_only = False

    @staticmethod
    def _hostname(value):
        return (urlparse("//" + value).hostname or "").lower() if value else ""

    def _origin_ok(self):
        # Blocks cross-site requests (another web page POSTing /api/reset) and DNS rebinding:
        # both the Host header and, when present, the Origin header must name an allowed host.
        if self._hostname(self.headers.get("Host", "")) not in self.allowed_hosts:
            return False
        origin = self.headers.get("Origin")
        if origin is None:
            return True
        return (urlparse(origin).hostname or "").lower() in self.allowed_hosts

    def _do_reset(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as rs:
            rs.sendto(b"RESET", (self.qnx_ip, self.telemetry_port))
        time.sleep(0.15)
        t = poll_telemetry(self.qnx_ip, self.telemetry_port)
        if not t:
            return {"ok": False, "accepted": False, "reason": "no telemetry - reset result unknown, assume stopped"}
        code = t["last_reset_result"]
        return {"ok": True, "accepted": code == 0 and t["state"] == 0,
                "reason": RESET_REASONS.get(code, "unknown"), "state": t["state"]}

    def do_POST(self):
        if self.read_only or not self._origin_ok():
            self._json({"ok": False, "accepted": False,
                        "error": "view-only dashboard" if self.read_only else "request origin not allowed",
                        "reason": "this dashboard is view-only" if self.read_only else "request origin not allowed"}, status=403)
            return
        try:
            length = int(self.headers.get("Content-Length", 0))
        except ValueError:
            length = -1
        if length < 0 or length > MAX_UPLOAD_BYTES:
            self.send_response(413)
            self.end_headers()
            return
        raw = self.rfile.read(length) if length else b""

        if self.path == "/api/verify/start":
            if not self.verifier:
                self._json({"ok": False, "message": "verification is not available"}, status=503)
            else:
                ok, msg = self.verifier.start()
                self._json({"ok": ok, "message": msg}, status=200 if ok else 409)
            return
        if self.verifier and self.verifier.is_running():
            # The matrix owns the node while it runs: manual commands would corrupt the measurements.
            self._json({"ok": False, "accepted": False, "error": "a verification run is in progress",
                        "reason": "a verification run is in progress"}, status=409)
            return

        if self.path == "/api/upload-video":
            fname = unquote(self.headers.get("X-Filename", "upload.mp4"))
            try:
                w, h, nframes, blob = decode_video_to_gray_frames(raw, fname)
                push_frames_to_qnx(self.qnx_ip, self.ingest_port, w, h, nframes, blob)
                self._json({"ok": True, "frames": nframes})
            except (OSError, RuntimeError, ValueError, struct.error) as exc:
                self._json({"ok": False, "error": str(exc)})
            return

        if self.path == "/api/load-sample":
            try:
                search_dirs = [Path("."), Path.home() / "Downloads", Path.home() / "Desktop"]
                vids = []
                for d in search_dirs:
                    if d.exists():
                        vids.extend(sorted(d.glob("*.mp4"), key=lambda x: x.stat().st_mtime, reverse=True))
                        vids.extend(sorted(d.glob("*.mov"), key=lambda x: x.stat().st_mtime, reverse=True))
                if not vids:
                    self._json({"ok": False, "error": "No .mp4 or .mov found in project folder, Downloads, or Desktop"})
                    return
                chosen = vids[0]
                w, h, nframes, blob = decode_video_to_gray_frames(chosen.read_bytes(), chosen.name)
                push_frames_to_qnx(self.qnx_ip, self.ingest_port, w, h, nframes, blob)
                self._json({"ok": True, "filename": chosen.name, "frames": nframes})
            except (OSError, RuntimeError, ValueError, struct.error) as exc:
                self._json({"ok": False, "error": str(exc)})
            return

        if self.path == "/api/use-synthetic":
            try:
                push_frames_to_qnx(self.qnx_ip, self.ingest_port, 320, 240, 0, b"")
                self._json({"ok": True})
            except (OSError, RuntimeError) as exc:
                self._json({"ok": False, "error": str(exc)})
            return

        if self.path == "/api/reset":
            self._json(self._do_reset())
            return

        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            if self.path == "/api/zone":
                try:
                    pts = json.loads(raw.decode("utf-8")).get("pts", [])
                    coords = " ".join(f"{float(p['x']):.4f} {float(p['y']):.4f}" for p in pts)
                except (ValueError, KeyError, TypeError, AttributeError):
                    self._json({"ok": False, "error": "malformed polygon"})
                    return
                if 3 <= len(pts) <= 8:
                    # The gate is the authority: it rejects (and stops the machine on) an invalid polygon.
                    sock.sendto(f"ZONE {len(pts)} {coords}".encode(), (self.qnx_ip, self.telemetry_port))
            elif self.path == "/api/latch":
                data = json.loads(raw.decode("utf-8"))
                val = 1 if data.get("enabled") else 0
                sock.sendto(f"LATCH {val}".encode(), (self.qnx_ip, self.telemetry_port))
            elif self.path == "/api/chaos":
                sock.sendto(b"CHAOS", (self.qnx_ip, self.telemetry_port))
        finally:
            sock.close()
        self._json({"ok": True})

    def _json(self, obj, status=200):
        try:
            body = json.dumps(obj).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
        except (ConnectionAbortedError, ConnectionResetError, BrokenPipeError):
            return  # browser went away; nothing to do (the gate never depends on this UI)

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--qnx-ip", default="192.168.184.3")
    parser.add_argument("--qnx-port", type=int, default=9876)
    parser.add_argument("--ingest-port", type=int, default=9877)
    parser.add_argument("--frame-port", type=int, default=9878)
    parser.add_argument("--web-port", type=int, default=8080)
    parser.add_argument("--allow-host", action="append", default=[], metavar="HOSTNAME",
                        help="extra hostname the dashboard may be reached by (e.g. your nginx/tunnel domain); repeatable")
    parser.add_argument("--bind", default="127.0.0.1",
                        help="address to listen on (default localhost only; use 0.0.0.0 to share on your LAN, together with --allow-host and --read-only)")
    parser.add_argument("--read-only", action="store_true",
                        help="view-only: refuse every control request (use this for any shared/public tunnel)")
    args = parser.parse_args()
    Handler.qnx_ip = args.qnx_ip
    Handler.web_port = args.web_port
    Handler.allowed_hosts = {"localhost", "127.0.0.1"} | {h.lower() for h in args.allow_host}
    Handler.read_only = args.read_only
    Handler.telemetry_port = args.qnx_port
    Handler.ingest_port = args.ingest_port
    Handler.frame_client = FrameClient(args.qnx_ip, args.frame_port)
    Handler.cache = LiveCache(args.qnx_ip, args.qnx_port, Handler.frame_client)
    Handler.cache.start()
    Handler.verifier = verify.FaultMatrix(QnxIO(args.qnx_ip, args.qnx_port, args.ingest_port), Handler.cache.monitor, on_done=save_report)
    Handler.verifier.preload(load_report())
    mode = "VIEW-ONLY" if args.read_only else "control"
    print(f"Workcell Guard Control Plane ({mode}) live at http://localhost:{args.web_port} (QNX {args.qnx_ip})")
    ThreadingHTTPServer((args.bind, args.web_port), Handler).serve_forever()
