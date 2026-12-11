#!/usr/bin/env python3
"""Selection web service for the sliding-bearing groove-angle solver.

Serves the static selection page and a small JSON API backed by the C++
libbearing solver via ctypes. Stdlib only (no pip dependencies).

Endpoints:
  GET    /                     selection page
  GET    /static/<file>        static assets
  GET    /api/health           library version / readiness
  GET    /api/state            persisted conditions, h_min and saved slots
  POST   /api/analyze          compute feasible theta_g arcs (+ slot status)
  POST   /api/inspect          solve eps/beta/peak/cavitation at one theta_g
  POST   /api/slots            save a selected groove angle
  DELETE /api/slots/<id>       delete a saved slot
"""
from __future__ import annotations

import json
import os
import sys
import threading
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from bearing_client import BearingLib  # noqa: E402
from store import StateStore  # noqa: E402

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STATIC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")
DATA_PATH = os.environ.get("BEARING_DATA", os.path.join(REPO_ROOT, "data", "state.json"))
PORT = int(os.environ.get("BEARING_PORT", "8080"))
HOST = os.environ.get("BEARING_HOST", "0.0.0.0")

MAX_CONDITIONS = 6

LIB = BearingLib()
STORE = StateStore(DATA_PATH)
ANALYZE_LOCK = threading.Lock()  # serialise heavy scans; the C++ lib parallelises internally


# ---------------------------------------------------------------------------
# Domain helpers
# ---------------------------------------------------------------------------
def validate_conditions(payload: dict):
    conds = payload.get("conditions")
    if not isinstance(conds, list) or not (1 <= len(conds) <= MAX_CONDITIONS):
        raise ValueError(f"conditions must be a list of 1..{MAX_CONDITIONS} objects")
    out = []
    for i, c in enumerate(conds):
        if not isinstance(c, dict):
            raise ValueError(f"condition #{i + 1} must be an object")
        try:
            W = float(c["W"])
            U = float(c["U"])
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"condition #{i + 1} needs numeric W and U") from exc
        if not (W > 0 and U > 0 and W == W and U == U):
            raise ValueError(f"condition #{i + 1}: W and U must be positive finite numbers")
        out.append({"W": W, "U": U})
    try:
        h_min = float(payload.get("h_min", 0.1))
    except (TypeError, ValueError) as exc:
        raise ValueError("h_min must be a number") from exc
    if not (h_min > 0 and h_min == h_min):
        raise ValueError("h_min must be a positive finite number")
    return out, h_min


def angle_in_arcs(ang_deg: float, arcs) -> bool:
    a = float(ang_deg) % 360.0
    for arc in arcs or []:
        s = float(arc["start_deg"])
        length = float(arc["length_deg"])
        e = s + length
        if e <= 360.0 + 1e-9:
            if s - 1e-7 <= a <= e + 1e-7:
                return True
        else:
            if a >= s - 1e-7 or a <= e - 360.0 + 1e-7:
                return True
    return False


def slot_statuses(slots, analysis: dict):
    """Mark saved slots against the freshly computed per-condition arcs."""
    cond_arcs = [c.get("arcs", []) for c in analysis.get("conditions", [])]
    statuses = []
    for slot in slots:
        causes = []
        for i, arcs in enumerate(cond_arcs):
            if not angle_in_arcs(slot["theta_g_deg"], arcs):
                causes.append(i)
        st = dict(slot)
        st["valid"] = len(causes) == 0
        st["causes"] = causes  # zero-based condition indices
        st["cause_details"] = [
            {"index": i, **analysis["conditions"][i]}
            for i in causes if i < len(analysis.get("conditions", []))
        ]
        statuses.append(st)
    return statuses


def run_analyze(payload: dict) -> dict:
    conds, h_min = validate_conditions(payload)
    req = {"mode": "analyze", "conditions": conds, "h_min": h_min}
    with ANALYZE_LOCK:
        result = LIB.request(req)
    if not result.get("ok"):
        raise RuntimeError(result.get("error", "solver analyze failed"))
    STORE.save_conditions(conds, h_min)
    state = STORE.get()
    result["slot_status"] = slot_statuses(state.get("slots", []), result)
    result["persisted"] = {"conditions": conds, "h_min": h_min}
    return result


def run_inspect(payload: dict) -> dict:
    conds, h_min = validate_conditions(payload)
    try:
        theta = float(payload["theta_g_deg"])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("theta_g_deg is required and must be numeric") from exc
    theta %= 360.0
    req = {
        "mode": "inspect",
        "conditions": conds,
        "h_min": h_min,
        "theta_g_deg": theta,
        "want_field": bool(payload.get("want_field", True)),
        "field_ntheta": int(payload.get("field_ntheta", 160)),
        "field_nz": int(payload.get("field_nz", 41)),
        "field_condition": int(payload.get("field_condition", 0)),
    }
    seeds = payload.get("seeds")
    if isinstance(seeds, list) and seeds:
        eps = []
        beta_deg = []
        for s in seeds:
            if isinstance(s, dict):
                eps.append(float(s.get("eps", float("nan"))))
                beta_deg.append(float(s.get("beta_deg", float("nan"))))
            elif isinstance(s, (list, tuple)) and len(s) >= 2:
                eps.append(float(s[0]))
                beta_deg.append(float(s[1]))
            else:
                eps.append(float("nan"))
                beta_deg.append(float("nan"))
        req["seed_eps"] = eps
        req["seed_beta_deg"] = beta_deg
    result = LIB.request(req)
    if not result.get("ok"):
        raise RuntimeError(result.get("error", "solver inspect failed"))
    return result


# ---------------------------------------------------------------------------
# HTTP handler
# ---------------------------------------------------------------------------
CONTENT_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".js": "application/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".json": "application/json; charset=utf-8",
    ".svg": "image/svg+xml",
    ".png": "image/png",
    ".ico": "image/x-icon",
}


class Handler(BaseHTTPRequestHandler):
    server_version = "BearingSelector/1.0"
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):  # quieter logs
        sys.stderr.write("[web] %s - %s\n" % (self.address_string(), fmt % args))

    # -- helpers ------------------------------------------------------------
    def _send_json(self, obj, status=200):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _send_error_json(self, status, message):
        self._send_json({"ok": False, "error": message}, status=status)

    def _read_json(self):
        length = int(self.headers.get("Content-Length", "0") or "0")
        if length <= 0:
            return {}
        if length > 2_000_000:
            raise ValueError("request body too large")
        raw = self.rfile.read(length)
        return json.loads(raw.decode("utf-8"))

    def _serve_static(self, rel: str):
        if rel in ("", "/"):
            rel = "index.html"
        rel = rel.lstrip("/")
        # Prevent path traversal.
        full = os.path.normpath(os.path.join(STATIC_DIR, rel))
        if not full.startswith(os.path.normpath(STATIC_DIR) + os.sep) and full != os.path.normpath(STATIC_DIR):
            self._send_error_json(403, "forbidden")
            return
        if os.path.isdir(full):
            full = os.path.join(full, "index.html")
        if not os.path.isfile(full):
            self._send_error_json(404, "not found")
            return
        ext = os.path.splitext(full)[1].lower()
        ctype = CONTENT_TYPES.get(ext, "application/octet-stream")
        with open(full, "rb") as f:
            body = f.read()
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        if ext in (".html", ".js", ".css"):
            self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.wfile.write(body)

    # -- routing ------------------------------------------------------------
    def do_GET(self):
        try:
            path = urlparse(self.path).path
            if path == "/api/health":
                self._send_json({"ok": True, "version": LIB.version(),
                                 "lib": LIB.path, "data": DATA_PATH})
            elif path == "/api/state":
                self._send_json({"ok": True, "state": STORE.get(),
                                 "max_conditions": MAX_CONDITIONS})
            elif path in ("/", "/index.html"):
                self._serve_static("index.html")
            elif path.startswith("/static/"):
                self._serve_static(path[len("/static/"):])
            elif path.startswith("/api/"):
                self._send_error_json(404, "unknown API route")
            else:
                self._serve_static(path)
        except Exception as exc:  # pragma: no cover
            traceback.print_exc()
            self._send_error_json(500, f"server error: {exc}")

    def do_POST(self):
        try:
            path = urlparse(self.path).path
            payload = self._read_json()
            if path == "/api/analyze":
                self._send_json(run_analyze(payload))
            elif path == "/api/inspect":
                self._send_json(run_inspect(payload))
            elif path == "/api/slots":
                theta = payload.get("theta_g_deg")
                try:
                    theta = float(theta)
                except (TypeError, ValueError):
                    self._send_error_json(400, "theta_g_deg must be numeric")
                    return
                if not (0.0 <= theta < 360.0 and theta == theta):
                    self._send_error_json(400, "theta_g_deg must be in [0,360)")
                    return
                slot = STORE.add_slot(theta, payload.get("label"))
                self._send_json({"ok": True, "slot": slot, "state": STORE.get()})
            else:
                self._send_error_json(404, "unknown API route")
        except ValueError as exc:
            self._send_error_json(400, str(exc))
        except Exception as exc:
            traceback.print_exc()
            self._send_error_json(500, f"solver error: {exc}")

    def do_DELETE(self):
        try:
            path = urlparse(self.path).path
            prefix = "/api/slots/"
            if path.startswith(prefix):
                sid = path[len(prefix):].strip("/")
                ok = STORE.delete_slot(sid)
                self._send_json({"ok": ok, "state": STORE.get()}, status=200 if ok else 404)
            else:
                self._send_error_json(404, "unknown API route")
        except Exception as exc:
            traceback.print_exc()
            self._send_error_json(500, f"server error: {exc}")


def main():
    server = ThreadingHTTPServer((HOST, PORT), Handler)
    print(f"[web] bearing selector listening on http://{HOST}:{PORT}", flush=True)
    print(f"[web] solver library: {LIB.path} (version {LIB.version()})", flush=True)
    print(f"[web] state file: {DATA_PATH}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
