"""Operator interface over HTTP (the "arm signal from the operator's computer" in the PAR).

    GET  /              operator page: live map + state + Start / Abort (RTL) / Land / Reset
    GET  /status        JSON snapshot (what the page draws); token_ok says whether the X-Token sent
                        with it would be accepted, so a page opened without the token says so at once
    POST /cmd/<name>    start | abort | land | reset      (header X-Token when a token is set)
    POST /sim/<fault>   simulator only: inject a fault (GPS glitch, low battery, link drop, ...)

`bonq-auto run` always has a token (--token, $BONQ_TOKEN, or a random one printed at start): open
the page as http://<pi>:8081/?token=<token>. POSTs carrying an Origin header from another site are
refused, so a web page open in the operator's browser can't press Start.

The map is drawn in local metres around home with no map tiles, so it works with no internet at
the field. The RC transmitter's mode switch and kill switch remain the primary safety controls -
this page is not a substitute for them.
"""

from __future__ import annotations

import hmac
import json
import math
import threading
from urllib.parse import urlsplit
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PAGE = r"""<!doctype html><html><head><meta charset="utf-8"><title>BONQ autonomy</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
:root{--bg:#0f1115;--panel:#171a21;--line:#2a2f3a;--txt:#d8dde6;--dim:#8a93a3;--ok:#3ecf8e;--bad:#ff5d5d;--warn:#f5b041;--info:#5aa9ff}
*{box-sizing:border-box}html,body{margin:0;height:100%;background:var(--bg);color:var(--txt);font:14px system-ui,sans-serif}
#app{display:grid;grid-template-columns:1fr 380px;height:100vh}
#mapwrap{position:relative;min-height:320px}canvas{display:block;width:100%;height:100%;cursor:grab}
#mapbar{position:absolute;top:10px;left:10px;display:flex;gap:6px}
#mapbar button{background:#232834;color:var(--txt);border:1px solid var(--line);border-radius:5px;padding:5px 10px;cursor:pointer}
#mapbar button.on{border-color:var(--info);color:var(--info)}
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
@media (max-width:900px){#app{grid-template-columns:1fr;grid-template-rows:55vh auto;height:auto}#side{border-left:0;border-top:1px solid var(--line)}}
</style></head><body><div id="app">
<div id="mapwrap"><canvas id="map"></canvas>
 <div id="mapbar"><button id="fit">Fit</button><button id="follow">Follow</button></div>
 <div id="legend">
  <div><i style="background:#ff5d5d55;border:1px dashed #ff5d5d"></i>geofence</div>
  <div><i style="background:#5aa9ff"></i>route / aircraft</div>
  <div><i style="background:#5aa9ff33"></i>camera footprint</div>
  <div><i style="background:#f5b041"></i>search points / candidate fixes</div>
  <div><i style="background:#3ecf8e"></i>confirmed fixes / locked target</div>
  <div id="lg-sim" style="display:none"><i style="background:#ff2d55"></i>sim: true target / decoys</div>
 </div></div>
<div id="side">
 <div id="lock">CONTROLS LOCKED: this page was opened without the current token, so Start, Abort and
  Land will be refused. Reopen it as http://&lt;pi&gt;:8081/?token=... (the token is in
  /etc/default/bonq-autonomy, or printed by a manual <code>bonq-auto run</code>).</div>
 <div id="banner"><span id="state">connecting...</span><span id="since"></span><div id="reason"></div></div>
 <div class="btns" id="cmds"><button id="start">Start mission</button><button id="abort">Abort (RTL)</button>
  <button id="land">Land now</button><button id="reset">Reset</button></div>
 <div id="msg"></div>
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
    ['Altitude (home) / AGL', `${fmt(t.alt_rel)} m / ${fmt(t.rangefinder_m)} m`],
    ['Ground speed / heading', `${fmt(gs)} m/s / ${fmt(((t.yaw || 0) / rad + 360) % 360, 0)}°`],
    ['Battery', t.battery_pct == null ? '-' : t.battery_pct + ' %', t.battery_pct != null && t.battery_pct < 30 ? 'bad' : ''],
    ['GPS', `fix ${t.gps_fix}, ${t.sats} sats`, t.gps_fix >= 3 ? 'ok' : 'bad'],
    ['FC link', t.link_age_s + ' s', t.link_age_s < 2 ? 'ok' : 'bad'],
    ['Battery voltage', t.voltage == null ? '-' : t.voltage.toFixed(2) + ' V'],
    ['Vision', !S.vision_used ? 'not used' : (S.vision_age_s == null ? 'no frames yet' : S.vision_age_s + ' s'), !S.vision_used || (S.vision_age_s != null && S.vision_age_s < 1) ? 'ok' : 'bad'],
  ]);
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

async function poll() {
  try {
    S = await (await fetch('/status', {headers: {'X-Token': tok}})).json();
    $('lock').style.display = S.token_ok === false ? 'block' : 'none';
    $('cmds').classList.toggle('locked', S.token_ok === false);
    const G = S.geometry;
    if (!origin) origin = G.home || (G.fence && G.fence[0]) || (S.map.aircraft && [S.map.aircraft.lat, S.map.aircraft.lon]);
    panel(); draw();
  } catch (e) { $('state').textContent = 'no connection'; $('reason').textContent = String(e); }
  setTimeout(poll, 250);
}
poll();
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
          actions: dict | None = None) -> ThreadingHTTPServer:
    """`actions`: name -> (label, callable), exposed as POST /sim/<name> (simulator fault injection)."""
    actions = actions or {}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, code, body: bytes, ctype="text/plain; charset=utf-8"):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/":
                self._send(HTTPStatus.OK, PAGE.encode(), "text/html; charset=utf-8")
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
            if path.startswith("/sim/") and path[len("/sim/"):] in actions:
                actions[path[len("/sim/"):]][1]()
                autonomy.event("sim_fault", fault=path[len("/sim/"):])
                return self._send(HTTPStatus.OK, b"injected")
            self._send(HTTPStatus.NOT_FOUND, b"not found")

    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True, name="control-http").start()
    return server
