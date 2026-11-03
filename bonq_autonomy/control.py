"""Operator interface over HTTP (the "arm signal from the operator's computer" in the PAR).

    GET  /             status page with Start / Abort (RTL) / Land / Reset buttons
    GET  /status       JSON snapshot
    POST /cmd/<name>   start | abort | land | reset      (header X-Token if --token is set)

Abort and Land are always accepted while flying. The RC transmitter's mode switch and kill switch
remain the primary safety controls - this page is not a substitute for them.
"""

from __future__ import annotations

import hmac
import json
import threading
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>BONQ autonomy</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>body{margin:0;padding:12px 16px;background:#111;color:#ddd;font:15px system-ui,sans-serif}
h1{font-size:28px;margin:4px 0}#reason{color:#aaa;margin-bottom:12px}
button{font-size:18px;padding:12px 18px;margin:0 8px 8px 0;border:0;border-radius:6px;cursor:pointer}
#start{background:#2a7}#abort{background:#d33;color:#fff}#land{background:#e90}#reset{background:#555;color:#fff}
pre{background:#1b1b1b;padding:10px;overflow:auto;font-size:12px}</style></head><body>
<h1 id="state">...</h1><div id="reason"></div>
<button id="start">Start</button><button id="abort">Abort (RTL)</button><button id="land">Land now</button>
<button id="reset">Reset</button><div id="msg"></div><pre id="s"></pre>
<script>
const tok = new URLSearchParams(location.search).get('token') || '';
for (const c of ['start','abort','land','reset']) document.getElementById(c).onclick = async () => {
  if (c === 'start' && !confirm('Start the mission? The aircraft will arm and take off.')) return;
  const r = await fetch('/cmd/' + c, {method: 'POST', headers: {'X-Token': tok}});
  document.getElementById('msg').textContent = c + ': ' + (await r.text());
};
setInterval(async () => { try {
  const j = await (await fetch('/status')).json();
  document.getElementById('state').textContent = j.state + '  (' + j.since_s + ' s)';
  document.getElementById('reason').textContent = j.reason;
  document.getElementById('s').textContent = JSON.stringify(j, null, 1);
} catch (e) { document.getElementById('state').textContent = 'no connection'; } }, 1000);
</script></body></html>"""


def serve(autonomy, host: str = "0.0.0.0", port: int = 8081, token: str | None = None) -> ThreadingHTTPServer:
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
                self._send(HTTPStatus.OK, json.dumps(autonomy.status(), default=str).encode(), "application/json")
            else:
                self._send(HTTPStatus.NOT_FOUND, b"not found")

        def do_POST(self):
            path = self.path.split("?")[0]
            if not path.startswith("/cmd/"):
                return self._send(HTTPStatus.NOT_FOUND, b"not found")
            if token and not hmac.compare_digest(self.headers.get("X-Token", ""), token):
                return self._send(HTTPStatus.FORBIDDEN, b"bad token")
            name = path[len("/cmd/"):]
            if autonomy.request(name):
                self._send(HTTPStatus.OK, b"queued")
            else:
                self._send(HTTPStatus.BAD_REQUEST, b"unknown command")

    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True, name="control-http").start()
    return server
