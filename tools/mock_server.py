#!/usr/bin/env python3
"""Serve main/web/index.html with a fake HUD API, to work on the web page without the board.

    python3 tools/mock_server.py            # then open http://127.0.0.1:8766
    python3 tools/mock_server.py 8780       # other port
"""
import json
import math
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

ROOT = Path(__file__).resolve().parent.parent
START = time.time()
CONFIG = {
    "mode": 0, "orient": 1, "bright_day": 100, "bright_night": 25, "dim_source": 2,
    "screen_off_s": 60, "sleep_probe_s": 10,
    "lamp_req_id": 0x770, "lamp_rsp_id": 0x778, "lamp_did": 0, "lamp_byte": 0, "lamp_mask": 1,
    "sens_req_id": 0x770, "sens_rsp_id": 0x778, "sens_did": 0, "sens_byte": 0, "sens_len": 1,
    "sens_invert": 0, "sens_dark": 40, "sens_light": 60, "rpm_max": 7000, "rpm_redline": 6250,
    "rpm_shift": 6500, "speed_scale": 100, "boost_psi": 0, "boost_warn_kpa": 160,
    "gear_ratios": "", "turn_enable": 0, "turn_req_id": 0x770, "turn_rsp_id": 0x778,
    "turn_did": 0, "turn_l_byte": 0, "turn_l_mask": 1, "turn_r_byte": 0, "turn_r_mask": 2,
    "turn_hold_ms": 800, "scan_req_id": 0x770, "scan_rsp_id": 0x778, "scan_start": 0xB000,
    "scan_end": 0xB0FF, "ap_ssid": "HUD-AvanteN", "ap_pass_set": True, "sta_ssid": "",
    "sta_pass_set": False, "wifi_off_min": 0,
}
REBOOT_KEYS = {"mode", "scan_req_id", "scan_rsp_id", "scan_start", "scan_end",
               "ap_ssid", "ap_pass", "sta_ssid", "sta_pass", "wifi_off_min"}
LOG = []


def log(line):
    LOG.append(f"I ({int((time.time() - START) * 1000)}) mock: {line}\n")


class Handler(BaseHTTPRequestHandler):
    def _send(self, code, body, ctype="application/json", headers=None):
        data = body.encode() if isinstance(body, str) else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        for k, v in (headers or {}).items():
            self.send_header(k, v)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, *args):
        pass

    def do_GET(self):
        u = urlparse(self.path)
        if u.path == "/":
            self._send(200, (ROOT / "main/web/index.html").read_bytes(), "text/html; charset=utf-8")
        elif u.path == "/api/config":
            self._send(200, json.dumps(CONFIG))
        elif u.path == "/api/info":
            self._send(200, json.dumps({"version": "0.2.0", "project": "hud_avanten",
                                        "partition": "ota_0", "chip_rev": "v3.1", "idf": "v5.5.6"}))
        elif u.path == "/api/live":
            t = time.time() - START
            rpm = int(2500 + 2000 * math.sin(t))
            self._send(200, json.dumps({
                "rpm": rpm, "speed": int(80 + 20 * math.sin(t / 3)), "map": 101.3 + rpm / 40,
                "baro": 101.3, "boost": rpm / 40, "turn_l": int(t) % 4 == 0, "turn_r": False,
                "link": True, "mode": CONFIG["mode"], "uptime": int(t), "clients": 1,
                "sta_ip": "", "heap": 123456,
                "night": int(t / 12) % 2 == 1, "night_known": True, "screen_on": True,
                "light": int(50 + 40 * math.sin(t / 6))}))
        elif u.path == "/api/log":
            since = int(parse_qs(u.query).get("since", ["0"])[0])
            log(f"rpm sample at {time.time() - START:.1f}s")
            text = "".join(LOG[since:])
            self._send(200, text, "text/plain; charset=utf-8", {"X-Next": str(len(LOG))})
        else:
            self._send(404, '{"ok":false,"error":"not found"}')

    def do_POST(self):
        n = int(self.headers.get("Content-Length", 0))
        body = self.rfile.read(n)
        if self.path == "/api/config":
            try:
                data = json.loads(body)
            except ValueError:
                return self._send(400, '{"ok":false,"error":"invalid JSON"}')
            reboot = any(k in REBOOT_KEYS and CONFIG.get(k) != v for k, v in data.items())
            for k, v in data.items():
                if k.endswith("_pass"):
                    CONFIG[k + "_set"] = True
                else:
                    CONFIG[k] = v
            log(f"settings saved: {sorted(data)}")
            self._send(200, json.dumps({"ok": True, "reboot": reboot}))
        elif self.path == "/api/ota":
            ok = body[:1] == b"\xe9"
            log(f"OTA {len(body)} bytes {'ok' if ok else 'rejected'}")
            self._send(200 if ok else 400, '{"ok":true}' if ok else
                       '{"ok":false,"error":"not an ESP32 application image"}')
        elif self.path == "/api/reboot":
            self._send(200, '{"ok":true}')
        else:
            self._send(404, '{"ok":false,"error":"not found"}')


if __name__ == "__main__":
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8766
    try:
        server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    except OSError:
        sys.exit(f"Port {port} is in use (a mock server may already be running: "
                 f"open http://127.0.0.1:{port}). Or pass another port: "
                 f"python3 tools/mock_server.py {port + 1}")
    print(f"mock HUD on http://127.0.0.1:{port}  (Ctrl+C to stop)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
