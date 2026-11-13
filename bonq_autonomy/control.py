"""Operator interface over HTTP (the "arm signal from the operator's computer" in the PAR).

    GET  /              operator page: live map + state + Start / Abort (RTL) / Land / Reset
    GET  /status        JSON snapshot (what the page draws); token_ok says whether the X-Token sent
                        with it would be accepted, so a page opened without the token says so at once
    POST /cmd/<name>    start | abort | land | reset      (header X-Token when a token is set)
    POST /sim/<fault>   simulator only: inject a fault (GPS glitch, low battery, link drop, ...)
    GET  /mission       the mission editor's fields (coordinates as text) and where it saves
    POST /mission/check {"fields": {...}} -> parse errors, mission problems, preview geometry
    GET  /basemap       the aerial image covering the mission (?lat=&lon= for another spot), or null
    GET  /basemap/<name>.jpg  that image (from `bonq-auto basemap`, in the --maps folder)
    POST /mission/save  same, then load it (only in IDLE / DONE, disarmed) and write the mission file,
                        keeping the previous one in .mission-backups/ (simulator: load only)

`bonq-auto run` always has a token (--token, $BONQ_TOKEN, or a random one printed at start): open
the page as http://<pi>:8081/?token=<token>. POSTs carrying an Origin header from another site are
refused, so a web page open in the operator's browser can't press Start.

The map is drawn in local metres around home with no online map tiles, so it works with no internet
at the field; an aerial image of the field downloaded beforehand (`bonq-auto basemap`, in --maps) is
drawn underneath when there is one. The RC transmitter's mode switch and kill switch remain the
primary safety controls - this page is not a substitute for them.
"""

from __future__ import annotations

import hmac
import json
import math
import threading
from datetime import datetime
from pathlib import Path
from urllib.parse import parse_qs, urlsplit
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from . import basemap, mission_edit

MAX_BODY = 64 * 1024

PAGE = r"""<!doctype html><html><head><meta charset="utf-8"><title>BONQ autonomy</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
:root{--bg:#0f1115;--panel:#171a21;--line:#2a2f3a;--txt:#d8dde6;--dim:#8a93a3;--ok:#3ecf8e;--bad:#ff5d5d;--warn:#f5b041;--info:#5aa9ff;--draft:#b48cff}
*{box-sizing:border-box}html,body{margin:0;height:100%;background:var(--bg);color:var(--txt);font:14px system-ui,sans-serif}
#app{display:grid;grid-template-columns:1fr 380px;height:100vh}
#mapwrap{position:relative;min-height:320px}canvas{display:block;width:100%;height:100%;cursor:grab}
#mapbar{position:absolute;top:10px;left:10px;display:flex;gap:6px}
#mapbar button{background:#232834;color:var(--txt);border:1px solid var(--line);border-radius:5px;padding:5px 10px;cursor:pointer}
#mapbar button.on{border-color:var(--info);color:var(--info)}
#editor .target{border-color:var(--draft)}
#legend{position:absolute;bottom:10px;right:10px;background:rgba(15,17,21,.85);border:1px solid var(--line);border-radius:6px;padding:6px 10px;font-size:12px;line-height:1.6}
#legend i{display:inline-block;width:10px;height:10px;margin-right:6px;border-radius:2px;vertical-align:-1px}
#side{background:var(--panel);border-left:1px solid var(--line);overflow:auto;padding:14px}
#state{font-size:26px;font-weight:700;letter-spacing:.5px}#since{color:var(--dim);font-size:13px;margin-left:6px}
#banner{border-left:5px solid var(--dim);padding:6px 10px;margin-bottom:10px;background:#12151b;border-radius:4px}
#reason{color:var(--dim);margin-top:2px}
.btns{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin:10px 0}
.btns button{font-size:16px;padding:11px;border:0;border-radius:6px;cursor:pointer;font-weight:600}
#start{background:var(--ok);color:#06210f}#abort{background:var(--bad);color:#fff}#land{background:var(--warn);color:#2b1a00}#reset{background:#3a4050;color:#fff}
h3{font-size:12px;text-transform:uppercase;letter-spacing:1px;color:var(--dim);margin:16px 0 6px;font-weight:600}
table{width:100%;border-collapse:collapse}td{padding:3px 0;border-bottom:1px solid #1f232c}td:last-child{text-align:right;font-variant-numeric:tabular-nums}
.ok{color:var(--ok)}.bad{color:var(--bad)}.warn{color:var(--warn)}
#hist div{padding:3px 0;border-bottom:1px solid #1f232c;font-size:12px}#hist b{color:var(--txt)}#hist span{color:var(--dim)}
#sim{display:none}#sim .btns button{font-size:13px;padding:8px;background:#2b3140;color:var(--txt);font-weight:500}
#msg{color:var(--dim);font-size:12px;min-height:16px}
#lock{display:none;background:var(--bad);color:#fff;font-weight:600;padding:10px;border-radius:6px;margin-bottom:10px}
.btns.locked button{opacity:.35}
#editbtn{width:100%;margin:0 0 8px;padding:9px;border:1px solid var(--line);border-radius:6px;background:#232834;color:var(--txt);font-weight:600;cursor:pointer}
#editbtn.on{border-color:var(--draft);color:var(--draft)}
#editor{border:1px solid var(--line);border-radius:6px;padding:10px;margin-bottom:8px;background:#12151b}
#editor[hidden],#editor [hidden]{display:none!important}
#editor label{display:block;font-size:12px;color:var(--dim);margin:8px 0 3px}
#editor input,#editor select,#editor textarea{width:100%;background:#0f1115;color:var(--txt);border:1px solid var(--line);border-radius:5px;padding:6px 8px;font:13px ui-monospace,Consolas,monospace}
#editor textarea{resize:vertical}
#editor .row{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:8px}
#editor .bad-input{border-color:var(--bad)}
#editor .err{color:var(--bad);font-size:12px;margin-top:3px;white-space:pre-line}
.ed-hint{font-size:11px;color:var(--dim);margin-top:4px}
#ed-problems{margin-top:10px;font-size:12px;display:grid;gap:3px}
#ed-save{background:var(--draft);color:#1b1030}#ed-save:disabled{opacity:.4;cursor:not-allowed}
#ed-close{background:#3a4050;color:#fff}
@media (max-width:900px){#app{grid-template-columns:1fr;grid-template-rows:55vh auto;height:auto}#side{border-left:0;border-top:1px solid var(--line)}}
</style></head><body><div id="app">
<div id="mapwrap"><canvas id="map"></canvas>
 <div id="mapbar"><button id="fit">Fit</button><button id="follow">Follow</button><button id="imgbtn" hidden>Imagery: dim</button></div>
 <div id="legend">
  <div><i style="background:#ff5d5d55;border:1px dashed #ff5d5d"></i>geofence</div>
  <div><i style="background:#5aa9ff"></i>route / aircraft</div>
  <div><i style="background:#5aa9ff33"></i>camera footprint</div>
  <div><i style="background:#f5b041"></i>search points / candidate fixes</div>
  <div><i style="background:#3ecf8e"></i>confirmed fixes / locked target</div>
  <div id="lg-sim" style="display:none"><i style="background:#ff2d55"></i>sim: true target / decoys</div>
  <div id="lg-draft" style="display:none"><i style="background:#b48cff"></i>mission being edited</div>
 </div></div>
<div id="side">
 <div id="lock">CONTROLS LOCKED: this page was opened without the current token, so Start, Abort and
  Land will be refused. Reopen it as http://&lt;pi&gt;:8081/?token=... (the token is in
  /etc/default/bonq-autonomy, or printed by a manual <code>bonq-auto run</code>).</div>
 <div id="banner"><span id="state">connecting...</span><span id="since"></span><div id="reason"></div></div>
 <div class="btns" id="cmds"><button id="start">Start mission</button><button id="abort">Abort (RTL)</button>
  <button id="land">Land now</button><button id="reset">Reset</button></div>
 <div id="msg"></div>
 <button id="editbtn">Edit mission</button>
 <div id="editor" hidden>
  <div id="ed-note" class="ed-hint"></div>
  <label for="ed-kind">Mission type</label>
  <select id="ed-kind"><option value="waypoints">waypoints</option><option value="payload">payload</option><option value="strike">strike</option></select>
  <label for="ed-name">Name</label><input id="ed-name" autocomplete="off">
  <label for="ed-fence">Geofence corners, one per line</label>
  <textarea id="ed-fence" rows="5" spellcheck="false"></textarea><div class="err" id="er-fence"></div>
  <div class="ed-hint" id="ed-clickhint"></div>
  <div class="ed-hint">Accepts 32.781349, -117.068395 &middot; 32&deg;46'52.9"N 117&deg;04'06.2"W &middot; N32 46.881 W117 04.104</div>
  <div class="row">
   <div><label for="ed-fence_max_alt_m">Fence ceiling (m)</label><input id="ed-fence_max_alt_m" inputmode="decimal"></div>
   <div><label for="ed-fence_action">On fence breach</label><select id="ed-fence_action"><option>RTL</option><option>LAND</option></select></div>
   <div><label for="ed-end">At the end</label><select id="ed-end"><option>RTL</option><option>LAND</option></select></div>
  </div>
  <label for="ed-waypoints">Waypoints in order, one per line</label>
  <textarea id="ed-waypoints" rows="4" spellcheck="false"></textarea><div class="err" id="er-waypoints"></div>
  <div class="tgt"><label for="ed-search_center">Search centre (the target's approximate position)</label>
   <input id="ed-search_center" autocomplete="off" spellcheck="false"><div class="err" id="er-search_center"></div></div>
  <div class="row">
   <div><label for="ed-takeoff_alt_m">Takeoff (m)</label><input id="ed-takeoff_alt_m" inputmode="decimal"></div>
   <div><label for="ed-cruise_alt_m">Cruise (m)</label><input id="ed-cruise_alt_m" inputmode="decimal"></div>
   <div><label for="ed-cruise_speed_ms">Speed (m/s)</label><input id="ed-cruise_speed_ms" inputmode="decimal"></div>
  </div>
  <div class="row tgt">
   <div><label for="ed-search_alt_m">Search alt (m)</label><input id="ed-search_alt_m" inputmode="decimal"></div>
   <div><label for="ed-camera_pitch_deg">Camera pitch (&deg;)</label><input id="ed-camera_pitch_deg" inputmode="decimal"></div>
   <div class="pay"><label for="ed-drop_alt_m">Drop alt (m)</label><input id="ed-drop_alt_m" inputmode="decimal"></div>
   <div class="stk"><label for="ed-strike_approach_alt_m">Strike approach (m)</label><input id="ed-strike_approach_alt_m" inputmode="decimal"></div>
  </div>
  <div id="ed-problems"></div>
  <div class="btns"><button id="ed-save" disabled>Save &amp; load</button><button id="ed-close">Close</button></div>
  <div id="ed-msg" class="ed-hint"></div>
 </div>
 <h3>Aircraft</h3><table id="tel"></table>
 <h3 id="dh">Detail</h3><table id="detail"></table>
 <div id="sim"><h3>Simulator faults</h3><div class="btns" id="simbtns"></div><table id="simtab"></table></div>
 <h3>Transitions</h3><div id="hist"></div>
</div></div>
<script>
const tok = new URLSearchParams(location.search).get('token') || '';
const $ = id => document.getElementById(id);
const cv = $('map'), g = cv.getContext('2d');
const q = new URLSearchParams(location.search);
let S = null, origin = null, view = {cx: 0, cy: 0, k: 2}, fitted = false, follow = q.get('follow') === '1';
let editing = false, draft = null, edTimer = null, edSeq = 0, edOK = false;
let base = null, baseImg = null, baseMode = 1, baseQ = null, edTarget = 'fence', down = null;   // baseMode: 0 off, 1 dim, 2 bright
const fixedScale = parseFloat(q.get('scale')) || 0;   // ?scale=8 -> 8 px per metre (with ?follow=1: zoomed chase view)
const R = 6371000, rad = Math.PI / 180;

function loc(p) { // [lat, lon] -> [east, north] metres from origin
  return [(p[1] - origin[1]) * rad * R * Math.cos((p[0] + origin[0]) / 2 * rad), (p[0] - origin[0]) * rad * R];
}
function scr(xy) { return [cv.width / 2 + (xy[0] - view.cx) * view.k, cv.height / 2 - (xy[1] - view.cy) * view.k]; }
function P(p) { return scr(loc(p)); }

function fit() {
  if (!S || !origin) return;
  const G = S.geometry, pts = [].concat(G.fence || [], G.route || [], G.search || []);
  if (editing && draft) pts.push(...(draft.fence || []), ...(draft.route || []), ...(draft.search || []));
  if (S.map.aircraft) pts.push([S.map.aircraft.lat, S.map.aircraft.lon]);
  if (G.home) pts.push(G.home);
  if (!pts.length) return;
  const xy = pts.map(loc), xs = xy.map(p => p[0]), ys = xy.map(p => p[1]);
  const w = Math.max(...xs) - Math.min(...xs) || 50, h = Math.max(...ys) - Math.min(...ys) || 50;
  view.cx = (Math.max(...xs) + Math.min(...xs)) / 2; view.cy = (Math.max(...ys) + Math.min(...ys)) / 2;
  view.k = fixedScale ? fixedScale * (window.devicePixelRatio || 1) : Math.min(cv.width / (w * 1.15), cv.height / (h * 1.15));
  fitted = true;
}

function line(pts, close) { g.beginPath(); pts.forEach((p, i) => { const s = P(p); i ? g.lineTo(s[0], s[1]) : g.moveTo(s[0], s[1]); }); if (close) g.closePath(); }
function dot(p, r, fill, stroke) { const s = P(p); g.beginPath(); g.arc(s[0], s[1], r, 0, 7); if (fill) { g.fillStyle = fill; g.fill(); } if (stroke) { g.strokeStyle = stroke; g.stroke(); } }
function ring(p, metres, stroke, dash) { const s = P(p); g.beginPath(); g.setLineDash(dash || []); g.arc(s[0], s[1], Math.max(metres * view.k, 1), 0, 7); g.strokeStyle = stroke; g.stroke(); g.setLineDash([]); }
let labels = [];  // drawn last, highest priority first, skipping any that would overlap one already drawn
function label(p, text, color, dx = 8, dy = -8, pri = 1) { labels.push({s: P(p), text, color, dx, dy, pri}); }
function flushLabels(dpr) {
  g.font = (12 * dpr) + 'px system-ui'; const placed = [];
  labels.sort((a, b) => b.pri - a.pri).forEach(l => {
    const x = l.s[0] + l.dx * dpr, y = l.s[1] + l.dy * dpr, w = g.measureText(l.text).width, h = 12 * dpr;
    const r = [x - 2, y - h, x + w + 2, y + 3];
    if (placed.some(q => r[0] < q[2] && r[2] > q[0] && r[1] < q[3] && r[3] > q[1])) return;
    placed.push(r); g.fillStyle = l.color; g.fillText(l.text, x, y); });
  labels = [];
}

function draw() {
  const dpr = window.devicePixelRatio || 1, W = cv.clientWidth, H = cv.clientHeight;
  if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); fitted = false; }
  g.setTransform(1, 0, 0, 1, 0, 0); g.fillStyle = '#0f1115'; g.fillRect(0, 0, cv.width, cv.height);
  if (!S || !origin) return;
  if (!fitted) fit();
  const M = S.map, G = S.geometry, ac = M.aircraft;
  if (follow && ac) { const a = loc([ac.lat, ac.lon]); view.cx = a[0]; view.cy = a[1]; }
  g.lineWidth = 1 * dpr;
  if (base && baseImg && baseImg.complete && baseImg.naturalWidth && baseMode) {   // aerial image, north-up, by its corners
    const b = base.bounds, a = P([b.north, b.west]), c = P([b.south, b.east]);
    g.globalAlpha = baseMode === 2 ? 1 : 0.55; g.drawImage(baseImg, a[0], a[1], c[0] - a[0], c[1] - a[1]); g.globalAlpha = 1;
  }
  // grid
  const steps = [5, 10, 25, 50, 100, 250, 500, 1000]; const step = steps.find(s => s * view.k >= 70 * dpr) || 1000;
  g.strokeStyle = '#1a1e26'; g.beginPath();
  const x0 = view.cx - cv.width / 2 / view.k, x1 = view.cx + cv.width / 2 / view.k, y0 = view.cy - cv.height / 2 / view.k, y1 = view.cy + cv.height / 2 / view.k;
  for (let x = Math.floor(x0 / step) * step; x < x1; x += step) { const s = scr([x, 0]); g.moveTo(s[0], 0); g.lineTo(s[0], cv.height); }
  for (let y = Math.floor(y0 / step) * step; y < y1; y += step) { const s = scr([0, y]); g.moveTo(0, s[1]); g.lineTo(cv.width, s[1]); }
  g.stroke();
  // fence
  if (G.fence && G.fence.length > 2) { line(G.fence, true); g.fillStyle = 'rgba(255,93,93,.05)'; g.fill(); g.setLineDash([8 * dpr, 6 * dpr]); g.strokeStyle = '#ff5d5d'; g.lineWidth = 1.5 * dpr; g.stroke(); g.setLineDash([]); g.lineWidth = dpr; }
  if (G.search_center && G.max_target_dist_m) ring(G.search_center, G.max_target_dist_m, '#f5b04133', [4 * dpr, 6 * dpr]);
  // route
  if (G.route && G.route.length) {
    const r = G.home ? [G.home].concat(G.route) : G.route;
    line(r); g.strokeStyle = '#5aa9ff88'; g.lineWidth = 1.5 * dpr; g.stroke(); g.lineWidth = dpr;
    G.route.forEach((p, i) => { dot(p, 4 * dpr, '#5aa9ff');
      if (!G.search_center || p[0] !== G.search_center[0] || p[1] !== G.search_center[1]) label(p, 'WP' + (i + 1), '#5aa9ff'); });
  }
  if (editing && draft) {   // the mission being edited, in purple over the loaded one
    const D = draft, col = '#b48cff';
    if (D.fence && D.fence.length > 2) { line(D.fence, true); g.setLineDash([3 * dpr, 4 * dpr]); g.strokeStyle = col; g.lineWidth = 2 * dpr; g.stroke(); g.setLineDash([]); g.lineWidth = dpr; }
    if (D.route && D.route.length) {
      line(G.home ? [G.home].concat(D.route) : D.route); g.strokeStyle = col; g.lineWidth = 2 * dpr; g.stroke(); g.lineWidth = dpr;
      D.route.forEach((p, i) => { dot(p, 4 * dpr, col); label(p, 'new ' + (i + 1), col, 8, 14, 7); });
    }
    (D.search || []).forEach(p => dot(p, 4 * dpr, null, col));
  }
  if (G.home) { dot(G.home, 6 * dpr, '#0f1115', '#d8dde6'); label(G.home, 'H', '#d8dde6', -4, 4, 5); }
  // search points
  const cur = S.state === 'TARGET_SEARCH' && S.detail ? S.detail.point : -1;
  (G.search || []).forEach((p, i) => { dot(p, (i === cur ? 7 : 5) * dpr, i === cur ? '#f5b04166' : null, '#f5b041'); label(p, i ? 'S' + i : 'search', '#f5b041', 8, -8, i === cur ? 3 : 1); });
  // ruled out
  (M.ruled_out || []).forEach(p => { ring(p, G.rule_out_radius_m || 10, '#8a93a3', [3 * dpr, 3 * dpr]); const s = P(p), d = 5 * dpr; g.strokeStyle = '#8a93a3'; g.beginPath(); g.moveTo(s[0] - d, s[1] - d); g.lineTo(s[0] + d, s[1] + d); g.moveTo(s[0] + d, s[1] - d); g.lineTo(s[0] - d, s[1] + d); g.stroke(); label(p, 'ruled out', '#8a93a3', 8, -8, 4); });
  // camera footprint
  if (M.footprint && M.footprint.length > 2) { line(M.footprint, true); g.fillStyle = 'rgba(90,169,255,.10)'; g.fill(); g.strokeStyle = 'rgba(90,169,255,.35)'; g.stroke(); }
  // trail
  if (M.trail && M.trail.length > 1) { line(M.trail); g.strokeStyle = '#5aa9ff55'; g.lineWidth = 2 * dpr; g.stroke(); g.lineWidth = dpr; }
  // sim truth
  if (S.sim) {
    (S.sim.decoys || []).forEach(p => { const s = P(p), d = 5 * dpr; g.fillStyle = '#ff2d5588'; g.fillRect(s[0] - d, s[1] - d, 2 * d, 2 * d); label(p, 'decoy', '#ff2d55', 8, 14, 2); });
    if (S.sim.target) { dot(S.sim.target, Math.max(0.5 * view.k, 4 * dpr), '#ff2d55'); label(S.sim.target, 'true target', '#ff2d55', 8, 14, 2); }
  }
  // fixes
  (M.fixes || []).forEach(f => { const a = Math.max(0.15, 1 - f[3] / 30); g.globalAlpha = a; dot([f[0], f[1]], 2.5 * dpr, f[2] ? '#3ecf8e' : '#f5b041'); g.globalAlpha = 1; });
  if (M.standoff) { const s = P(M.standoff), d = 5 * dpr; g.strokeStyle = '#5aa9ff'; g.beginPath(); g.moveTo(s[0], s[1] - d); g.lineTo(s[0] + d, s[1]); g.lineTo(s[0], s[1] + d); g.lineTo(s[0] - d, s[1]); g.closePath(); g.stroke(); }
  if (M.estimate) { const s = P(M.estimate), d = 9 * dpr; g.strokeStyle = '#3ecf8e'; g.beginPath(); g.moveTo(s[0] - d, s[1]); g.lineTo(s[0] + d, s[1]); g.moveTo(s[0], s[1] - d); g.lineTo(s[0], s[1] + d); g.stroke(); label(M.estimate, 'estimate', '#3ecf8e', 10, -10, 6); }
  if (M.target) { const p = [M.target.lat, M.target.lon]; ring(p, 2, '#3ecf8e'); dot(p, 3 * dpr, '#3ecf8e'); label(p, 'TARGET (' + M.target.fixes + ' fixes)', '#3ecf8e', 10, -10, 8); }
  if (M.aim) dot(M.aim, 3 * dpr, null, '#ffffff');
  // aircraft
  if (ac) {
    const s = P([ac.lat, ac.lon]), a = ac.yaw_deg * rad, L = 12 * dpr;
    g.save(); g.translate(s[0], s[1]); g.rotate(a); g.beginPath(); g.moveTo(0, -L); g.lineTo(L * .6, L * .7); g.lineTo(0, L * .35); g.lineTo(-L * .6, L * .7); g.closePath();
    g.fillStyle = ac.armed ? '#5aa9ff' : '#8a93a3'; g.fill(); g.strokeStyle = '#0f1115'; g.stroke(); g.restore();
    label([ac.lat, ac.lon], (ac.alt == null ? '?' : ac.alt.toFixed(1)) + ' m', '#d8dde6', 14, 4, 10);
  }
  flushLabels(dpr);
  // scale bar + north
  const sb = step * view.k, bx = 14 * dpr, by = cv.height - 18 * dpr;
  g.strokeStyle = '#d8dde6'; g.lineWidth = 2 * dpr; g.beginPath(); g.moveTo(bx, by); g.lineTo(bx + sb, by); g.stroke(); g.lineWidth = dpr;
  g.fillStyle = '#d8dde6'; g.font = (12 * dpr) + 'px system-ui'; g.fillText(step + ' m', bx, by - 6 * dpr);
  g.fillText('N ↑', cv.width - 34 * dpr, 50 * dpr);
  if (base && baseMode) { g.font = (10 * dpr) + 'px system-ui'; g.fillStyle = '#8a93a3'; g.fillText(base.credit, bx, by - 22 * dpr); }
}

const CLS = {IDLE: '#8a93a3', PREFLIGHT: '#5aa9ff', DONE: '#b48cff', FAILSAFE: '#ff5d5d', PILOT_OVERRIDE: '#ff5d5d', LAND: '#f5b041', RETURN_HOME: '#f5b041', TARGET_SEARCH: '#f5b041', TARGET_ID: '#f5b041'};
function fmt(v, d = 1) { return v == null ? '-' : (typeof v === 'number' ? (Number.isInteger(v) ? String(v) : v.toFixed(d)) : String(v)); }
function rows(el, list) { el.innerHTML = list.map(([k, v, c]) => `<tr><td>${k}</td><td class="${c || ''}">${v}</td></tr>`).join(''); }

function panel() {
  const t = S.telemetry, gs = Math.hypot(t.vn || 0, t.ve || 0);
  $('state').textContent = S.state; $('since').textContent = S.since_s + ' s'; $('reason').textContent = S.reason;
  $('banner').style.borderLeftColor = CLS[S.state] || '#3ecf8e';
  rows($('tel'), [
    ['Mode', `${t.mode || '?'} ${t.armed ? '<span class="warn">ARMED</span>' : '<span>disarmed</span>'}`],
    ['Altitude (home) / AGL', `${fmt(t.alt_rel)} m / ${fmt(t.agl)} m`],
    ['Ground speed / heading', `${fmt(gs)} m/s / ${fmt(((t.yaw || 0) / rad + 360) % 360, 0)}°`],
    ['Battery', t.battery_pct == null ? '-' : t.battery_pct + ' %', t.battery_pct != null && t.battery_pct < 30 ? 'bad' : ''],
    ['GPS', `fix ${t.gps_fix}, ${t.sats} sats`, t.gps_fix >= 3 ? 'ok' : 'bad'],
    ['FC link', t.link_age_s + ' s', t.link_age_s < 2 ? 'ok' : 'bad'],
    ['Battery voltage', t.voltage == null ? '-' : t.voltage.toFixed(2) + ' V'],
    ['Vision', !S.vision_used ? 'not used' : (S.vision_age_s == null ? 'no frames yet' : S.vision_age_s + ' s'), !S.vision_used || (S.vision_age_s != null && S.vision_age_s < 1) ? 'ok' : 'bad'],
  ].concat(S.log_errors ? [['Flight log', `${S.log_errors} writes failed (SD card full / read-only?)`, 'bad']] : []));
  const d = S.detail || {}, list = [];
  if (d.checks) Object.entries(d.checks).forEach(([k, v]) => list.push([k.replace(/_/g, ' '), v ? '✓' : '✗', v ? 'ok' : 'bad']));
  else Object.entries(d).forEach(([k, v]) => list.push([k.replace(/_/g, ' '), Array.isArray(v) ? v.map(x => fmt(x, 6)).join(', ') : fmt(v, 2)]));
  Object.entries(S.result || {}).forEach(([k, v]) => list.push([k.replace(/_/g, ' '), typeof v === 'object' ? JSON.stringify(v) : String(v)]));
  if (S.sim && S.target && S.sim.target) list.push(['estimate vs truth', fmt(S.sim.target_error_m, 2) + ' m', 'ok']);
  $('dh').textContent = 'Detail: ' + S.state.toLowerCase().replace('_', ' ');
  rows($('detail'), list.length ? list : [['-', '']]);
  $('hist').innerHTML = S.history.slice().reverse().map(h => `<div><b>${h.from || '-'} → ${h.to}</b> <span>${h.reason}</span></div>`).join('');
  if (S.sim) {
    $('sim').style.display = 'block'; $('lg-sim').style.display = 'block';
    if (!$('simbtns').children.length) (S.sim.actions || []).forEach(([name, text]) => {
      const b = document.createElement('button'); b.textContent = text; b.onclick = () => post('/sim/' + name, text); $('simbtns').appendChild(b); });
    const tr = S.sim.truth || {};
    rows($('simtab'), [['Speed-up', 'x' + S.sim.speedup], ['True position', fmt(tr.lat, 6) + ', ' + fmt(tr.lon, 6)], ['True mode', tr.mode || '-']]);
  }
}

async function post(path, what) {
  const r = await fetch(path, {method: 'POST', headers: {'X-Token': tok}});
  $('msg').textContent = what + ': ' + (await r.text());
}
for (const c of ['start', 'abort', 'land', 'reset']) $(c).onclick = () => {
  if (c === 'start' && !confirm('Start the mission? The aircraft will arm and take off.')) return;
  post('/cmd/' + c, c);
};
if (follow) $('follow').classList.add('on');
$('fit').onclick = () => { follow = false; $('follow').classList.remove('on'); fit(); draw(); };
$('follow').onclick = () => { follow = !follow; $('follow').classList.toggle('on', follow); draw(); };

let drag = null;
cv.addEventListener('mousedown', e => { drag = [e.clientX, e.clientY]; follow = false; $('follow').classList.remove('on'); cv.style.cursor = 'grabbing'; });
window.addEventListener('mouseup', () => { drag = null; cv.style.cursor = 'grab'; });
window.addEventListener('mousemove', e => { if (!drag) return; const dpr = window.devicePixelRatio || 1;
  view.cx -= (e.clientX - drag[0]) * dpr / view.k; view.cy += (e.clientY - drag[1]) * dpr / view.k; drag = [e.clientX, e.clientY]; draw(); });
cv.addEventListener('wheel', e => { e.preventDefault(); const dpr = window.devicePixelRatio || 1, r = cv.getBoundingClientRect();
  const mx = (e.clientX - r.left) * dpr, my = (e.clientY - r.top) * dpr;
  const wx = view.cx + (mx - cv.width / 2) / view.k, wy = view.cy - (my - cv.height / 2) / view.k;
  view.k *= Math.exp(-e.deltaY * 0.0015); view.k = Math.min(Math.max(view.k, 0.05), 200);
  view.cx = wx - (mx - cv.width / 2) / view.k; view.cy = wy + (my - cv.height / 2) / view.k; draw(); }, {passive: false});
window.addEventListener('resize', draw);

const ED = ['kind', 'name', 'fence', 'fence_max_alt_m', 'fence_action', 'end', 'waypoints', 'search_center',
            'takeoff_alt_m', 'cruise_alt_m', 'cruise_speed_ms', 'search_alt_m', 'camera_pitch_deg', 'drop_alt_m',
            'strike_approach_alt_m'];
const ED_TEXT = ['fence', 'waypoints', 'search_center'];
const ED_LABEL = {kind: 'Mission type', name: 'Name', fence_max_alt_m: 'Fence ceiling', fence_action: 'On fence breach',
  end: 'At the end', takeoff_alt_m: 'Takeoff', cruise_alt_m: 'Cruise', cruise_speed_ms: 'Speed', search_alt_m: 'Search alt',
  camera_pitch_deg: 'Camera pitch', drop_alt_m: 'Drop alt', strike_approach_alt_m: 'Strike approach', _mission: 'Mission file'};
function edFields() { const f = {}; ED.forEach(k => { f[k] = $('ed-' + k).value; }); return f; }
function edKind() {
  const k = $('ed-kind').value;
  document.querySelectorAll('#editor .tgt').forEach(e => { e.hidden = k === 'waypoints'; });
  document.querySelectorAll('#editor .pay').forEach(e => { e.hidden = k !== 'payload'; });
  document.querySelectorAll('#editor .stk').forEach(e => { e.hidden = k !== 'strike'; });
}
function edOnGround() { return !!S && (S.state === 'IDLE' || S.state === 'DONE') && !(S.telemetry && S.telemetry.armed); }
function edButtons() {
  const ground = edOnGround();
  $('ed-save').disabled = !edOK || !ground || (S && S.token_ok === false);
  $('ed-save').title = !ground ? 'Saving works on the ground only (IDLE or DONE)' : (!edOK ? 'Fix the problems listed above first' : '');
}
async function edPost(path) {
  const r = await fetch(path, {method: 'POST', headers: {'X-Token': tok, 'Content-Type': 'application/json'},
                               body: JSON.stringify({fields: edFields()})});
  const text = await r.text();
  try { return JSON.parse(text); } catch (e) { return {ok: false, message: text}; }
}
function edShow(j) {
  const errs = j.errors || {};
  ED.forEach(k => $('ed-' + k).classList.toggle('bad-input', !!errs[k]));
  ED_TEXT.forEach(k => { $('er-' + k).textContent = (errs[k] || '').split('; ').join('\n'); });
  const box = $('ed-problems'); box.innerHTML = '';
  const add = (cls, text) => { const d = document.createElement('div'); d.className = cls; d.textContent = text; box.appendChild(d); };
  Object.entries(errs).forEach(([k, v]) => { if (!ED_TEXT.includes(k)) add('bad', (ED_LABEL[k] || k) + ': ' + v); });
  (j.problems || []).forEach(p => add('bad', p));
  if (j.message && !j.ok) add('bad', j.message);
  if (j.ok && j.summary) add('ok', 'Passes every check: ' + j.summary.route_points + ' route points, ' + j.summary.route_m + ' m.');
  edOK = !!j.ok;
  if (j.preview) draft = j.preview;
  edButtons();
  if (editing && draft) {   // keep the draft in view (it may be a different field)
    const pts = [].concat(draft.fence || [], draft.route || []);
    if (pts.length) loadBase([pts.reduce((a, p) => a + p[0], 0) / pts.length, pts.reduce((a, p) => a + p[1], 0) / pts.length]);
    if (!origin && pts.length) origin = pts[0];
    if (origin && pts.some(p => { const s = P(p); return s[0] < 0 || s[1] < 0 || s[0] > cv.width || s[1] > cv.height; })) fit();
  }
  draw();
}
async function edCheck() {
  const seq = ++edSeq;
  let j;
  try { j = await edPost('/mission/check'); } catch (e) { $('ed-msg').textContent = 'Check failed: ' + e; return; }
  if (seq === edSeq) edShow(j);   // drop answers to older drafts
}
function edSchedule() { clearTimeout(edTimer); edTimer = setTimeout(edCheck, 300); }
const ED_BOX = {fence: 'geofence corners', waypoints: 'waypoints', search_center: 'search centre'};
function edMark() {
  ED_TEXT.forEach(k => $('ed-' + k).classList.toggle('target', k === edTarget));
  $('ed-clickhint').textContent = 'Click the map to add a point to: ' + ED_BOX[edTarget] + ' (click a box to choose).';
}
ED_TEXT.forEach(k => $('ed-' + k).addEventListener('focus', () => { edTarget = k; edMark(); }));
function screenToLatLon(e) {
  const dpr = window.devicePixelRatio || 1, r = cv.getBoundingClientRect();
  const x = view.cx + ((e.clientX - r.left) * dpr - cv.width / 2) / view.k, y = view.cy - ((e.clientY - r.top) * dpr - cv.height / 2) / view.k;
  const lat = origin[0] + y / (R * rad);
  return [lat, origin[1] + x / (R * rad * Math.cos((lat + origin[0]) / 2 * rad))];
}
const fmt7 = v => v.toFixed(7).replace(/0+$/, '').replace(/\.$/, '');
cv.addEventListener('mousedown', e => { down = [e.clientX, e.clientY]; });
cv.addEventListener('click', e => {   // editor: a click (not a drag) adds the point under the cursor
  if (!editing || !origin || (down && Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 4)) return;
  const p = screenToLatLon(e), text = fmt7(p[0]) + ', ' + fmt7(p[1]), box = $('ed-' + edTarget);
  if (edTarget === 'search_center') box.value = text;
  else box.value = (box.value && !box.value.endsWith('\n') ? box.value + '\n' : box.value) + text;
  box.dispatchEvent(new Event('input'));
});
async function loadBase(point) {
  const qs = point ? '?lat=' + point[0] + '&lon=' + point[1] : '';
  if (qs === baseQ && base !== null) return;
  try {
    const j = await (await fetch('/basemap' + qs)).json();
    baseQ = qs;
    if (!j.map) { base = null; baseImg = null; $('imgbtn').hidden = true; draw(); return; }
    $('imgbtn').hidden = false;
    if (!base || base.url !== j.map.url) { baseImg = new Image(); baseImg.onload = draw; baseImg.src = j.map.url; }
    base = j.map; draw();
  } catch (e) { /* no imagery is fine */ }
}
$('imgbtn').onclick = () => { baseMode = (baseMode + 1) % 3; $('imgbtn').textContent = 'Imagery: ' + ['off', 'dim', 'bright'][baseMode]; draw(); };
async function edOpen() {
  let j;
  try { j = await (await fetch('/mission')).json(); } catch (e) { $('msg').textContent = 'mission editor: ' + e; return; }
  ED.forEach(k => { $('ed-' + k).value = j.fields[k] == null ? '' : j.fields[k]; });
  $('ed-note').textContent = j.path ? 'Saves to ' + j.path + '. The previous version is kept in .mission-backups/ next to it.'
                                    : 'Simulator: loads the mission without writing a file.';
  $('ed-msg').textContent = '';
  editing = true; draft = null; $('editor').hidden = false; $('lg-draft').style.display = 'block';
  $('editbtn').classList.add('on'); $('editbtn').textContent = 'Editing mission (draft in purple)';
  edKind(); edMark(); edCheck();
}
function edClose() {
  editing = false; draft = null; edOK = false; $('editor').hidden = true; $('lg-draft').style.display = 'none';
  $('editbtn').classList.remove('on'); $('editbtn').textContent = 'Edit mission'; loadBase(null); draw();
}
$('editbtn').onclick = () => { if (editing) edClose(); else edOpen(); };
$('ed-close').onclick = edClose;
$('ed-kind').addEventListener('change', edKind);
ED.forEach(k => { $('ed-' + k).addEventListener('input', edSchedule); $('ed-' + k).addEventListener('change', edSchedule); });
$('ed-save').onclick = async () => {
  $('ed-save').disabled = true; $('ed-msg').textContent = 'Saving...';
  let j;
  try { j = await edPost('/mission/save'); } catch (e) { $('ed-msg').textContent = 'Save failed: ' + e; edButtons(); return; }
  $('ed-msg').textContent = j.message || '';
  if (j.ok) { $('msg').textContent = 'mission: ' + j.message; origin = null; fitted = false; edClose(); }
  else { edShow(j); }
};

async function poll() {
  try {
    S = await (await fetch('/status', {headers: {'X-Token': tok}})).json();
    $('lock').style.display = S.token_ok === false ? 'block' : 'none';
    $('cmds').classList.toggle('locked', S.token_ok === false);
    const G = S.geometry;
    if (!origin) origin = G.home || (G.fence && G.fence[0]) || (S.map.aircraft && [S.map.aircraft.lat, S.map.aircraft.lon]);
    panel(); if (editing) edButtons(); draw();
  } catch (e) { $('state').textContent = 'no connection'; $('reason').textContent = String(e); }
  setTimeout(poll, 250);
}
poll();
loadBase(null); setInterval(() => { if (!editing) { baseQ = null; loadBase(null); } }, 15000);
</script></body></html>"""


def _json_safe(x):
    """Strict JSON: inf / nan (e.g. vision age before the first frame) become null, which a browser's
    JSON.parse accepts - `Infinity` would make the page show "no connection"."""
    if isinstance(x, float):
        return x if math.isfinite(x) else None
    if isinstance(x, dict):
        return {k: _json_safe(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_json_safe(v) for v in x]
    return x


def to_json(obj) -> bytes:
    return json.dumps(_json_safe(obj), default=str, allow_nan=False).encode()


def serve(autonomy, host: str = "0.0.0.0", port: int = 8081, token: str | None = None,
          actions: dict | None = None, mission_path: str | None = None,
          maps_dir: str | None = None) -> ThreadingHTTPServer:
    """`actions`: name -> (label, callable), exposed as POST /sim/<name> (simulator fault injection).
    `mission_path`: the file the mission editor saves to; None = load edited missions without saving."""
    actions = actions or {}
    save_lock = threading.Lock()

    def check(fields) -> tuple[dict, object]:
        m, errors = mission_edit.build(autonomy.mission, fields)
        if errors:
            return {"ok": False, "errors": errors, "problems": []}, None
        problems = m.problems()
        return {"ok": not problems, "errors": {}, "problems": problems, "preview": mission_edit.preview(m),
                "summary": m.summary()}, m

    def save(fields) -> tuple[int, dict]:
        with save_lock:
            res, m = check(fields)
            if not res["ok"]:
                return HTTPStatus.BAD_REQUEST, {**res, "message": "Not saved: fix the problems listed first."}
            when = datetime.now()
            tmp = mission_edit.write_tmp(mission_path, m) if mission_path else None
            ok, msg = autonomy.replace_mission(m)
            if not ok:
                if tmp:
                    tmp.unlink(missing_ok=True)
                return HTTPStatus.CONFLICT, {"ok": False, "message": f"Not loaded: {msg}."}
            if not tmp:
                return HTTPStatus.OK, {"ok": True, "message": "Loaded (simulator: no file written)."}
            backup = mission_edit.commit(mission_path, tmp, when)
            autonomy.event("mission_saved", path=str(mission_path), backup=str(backup) if backup else None)
            return HTTPStatus.OK, {"ok": True, "message": f"Loaded and saved to {mission_path}"
                                   + (f" (previous version: {backup.name})." if backup else ".")}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, code, body: bytes, ctype="text/plain; charset=utf-8", cache="no-store"):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", cache)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/":
                self._send(HTTPStatus.OK, PAGE.encode(), "text/html; charset=utf-8")
            elif path == "/basemap":
                qs = parse_qs(urlsplit(self.path).query)
                try:
                    point = (float(qs["lat"][0]), float(qs["lon"][0]))
                except (KeyError, ValueError, IndexError):
                    point = basemap.mission_point(autonomy.mission)
                info = basemap.find(maps_dir, point) if maps_dir else None
                out = None if not info else {
                    "url": f"/basemap/{info['name']}.jpg?v={info['mtime']}", "bounds": info["bounds"],
                    "credit": info.get("credit", basemap.CREDIT), "source": info.get("source", "")}
                self._send(HTTPStatus.OK, to_json({"map": out}), "application/json")
            elif path.startswith("/basemap/") and path.endswith(".jpg"):
                name = path[len("/basemap/"):-len(".jpg")]
                info = basemap.load(Path(maps_dir) / f"{name}.json") if maps_dir and basemap.NAME_RE.match(name) else None
                if not info:
                    return self._send(HTTPStatus.NOT_FOUND, b"not found")
                self._send(HTTPStatus.OK, info["path"].read_bytes(), "image/jpeg", cache="max-age=86400")
            elif path == "/favicon.ico":
                self._send(HTTPStatus.NO_CONTENT, b"")
            elif path == "/mission":
                self._send(HTTPStatus.OK, to_json({"fields": mission_edit.editable(autonomy.mission),
                                                   "path": str(mission_path) if mission_path else None}),
                           "application/json")
            elif path == "/status":
                st = dict(autonomy.status())
                st["token_ok"] = self._token_ok()
                if st.get("sim") is not None:
                    st["sim"] = {**st["sim"], "actions": [[k, v[0]] for k, v in actions.items()]}
                self._send(HTTPStatus.OK, to_json(st), "application/json")
            else:
                self._send(HTTPStatus.NOT_FOUND, b"not found")

        def _token_ok(self) -> bool:
            if not token:
                return True
            sent = self.headers.get("X-Token", "").encode("utf-8", "surrogateescape")
            return hmac.compare_digest(sent, token.encode("utf-8"))

        def _cross_site(self) -> bool:
            origin = self.headers.get("Origin")
            return bool(origin) and origin != "null" and urlsplit(origin).netloc != self.headers.get("Host", "")

        def do_POST(self):
            path = self.path.split("?")[0]
            if self._cross_site():
                return self._send(HTTPStatus.FORBIDDEN, b"cross-site request refused")
            if not self._token_ok():
                return self._send(HTTPStatus.FORBIDDEN, b"bad token (open the page with ?token=...)")
            if path.startswith("/cmd/"):
                ok = autonomy.request(path[len("/cmd/"):])
                return self._send(HTTPStatus.OK if ok else HTTPStatus.BAD_REQUEST, b"queued" if ok else b"unknown command")
            if path in ("/mission/check", "/mission/save"):
                n = int(self.headers.get("Content-Length") or 0)
                if not 0 < n <= MAX_BODY:
                    return self._send(HTTPStatus.BAD_REQUEST, b"missing or oversized body")
                try:
                    fields = json.loads(self.rfile.read(n))["fields"]
                    if not isinstance(fields, dict):
                        raise ValueError
                except (ValueError, KeyError, TypeError):
                    return self._send(HTTPStatus.BAD_REQUEST, b'expected {"fields": {...}}')
                try:
                    if path == "/mission/check":
                        code, res = HTTPStatus.OK, check(fields)[0]
                    else:
                        code, res = save(fields)
                except (OSError, ValueError) as e:      # file system / round-trip trouble: say so, keep serving
                    code, res = HTTPStatus.INTERNAL_SERVER_ERROR, {"ok": False, "message": f"Not saved: {e}"}
                return self._send(code, to_json(res), "application/json")
            if path.startswith("/sim/") and path[len("/sim/"):] in actions:
                actions[path[len("/sim/"):]][1]()
                autonomy.event("sim_fault", fault=path[len("/sim/"):])
                return self._send(HTTPStatus.OK, b"injected")
            self._send(HTTPStatus.NOT_FOUND, b"not found")

    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True, name="control-http").start()
    return server
