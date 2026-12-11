#!/usr/bin/env python3
"""End-to-end API check for the bearing selection service (stdlib only).

Usage:
    python3 scripts/e2e_check.py --base-url http://127.0.0.1:8080 \
        [--report /path/to/e2e_report.json]

Exits non-zero on any failed assertion. The script creates its own saved slots
and leaves them in the server state; the harness usually points the server at a
temporary data directory.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
import urllib.request
import urllib.error


def call(base: str, path: str, payload=None, method=None, timeout=180):
    url = base.rstrip("/") + path
    data = None
    headers = {}
    if payload is not None:
        data = json.dumps(payload).encode("utf-8")
        headers["Content-Type"] = "application/json"
        method = method or "POST"
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    t0 = time.time()
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            raw = resp.read()
            status = resp.status
    except urllib.error.HTTPError as e:
        raw = e.read()
        status = e.code
    dt = time.time() - t0
    try:
        obj = json.loads(raw.decode("utf-8"))
    except Exception:
        obj = {"_raw": raw.decode("utf-8", "replace")}
    return status, obj, dt


def arc_pieces(arc):
    s, L = arc["start_deg"], arc["length_deg"]
    e = s + L
    if e <= 360 + 1e-9:
        return [(s, min(360, e))]
    return [(s, 360), (0, e - 360)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--base-url", default="http://127.0.0.1:8080")
    ap.add_argument("--report", default=None)
    args = ap.parse_args()
    base = args.base_url
    report = {"base_url": base, "checks": [], "ok": True}

    def check(name, cond, detail=""):
        report["checks"].append({"name": name, "ok": bool(cond), "detail": detail})
        print(f"[{'PASS' if cond else 'FAIL'}] {name} {detail}")
        if not cond:
            report["ok"] = False

    # 1. health + static
    st, h, dt = call(base, "/api/health", method="GET")
    check("health", st == 200 and h.get("ok") and h.get("version"), f"v={h.get('version')} {dt:.2f}s")
    for path in ["/", "/static/app.js", "/static/styles.css"]:
        st, _, _ = call(base, path, method="GET")
        check(f"static {path}", st == 200, f"HTTP {st}")

    conds = [{"W": 2.0, "U": 1.0}, {"W": 4.0, "U": 0.5}]
    h_min = 0.1

    # 2. analyze (timed; must be < 30 s on the test host)
    st, ana, dt = call(base, "/api/analyze", {"conditions": conds, "h_min": h_min}, timeout=180)
    check("analyze http", st == 200 and ana.get("ok"), f"{dt:.1f}s")
    elapsed = ana.get("elapsed_ms", 1e9) / 1000
    check("analyze under 30s", elapsed <= 30.0, f"solver {elapsed:.1f}s / wall {dt:.1f}s")
    segs = ana.get("segments", [])
    check("segments non-empty", len(segs) >= 1, f"{[(s['start_deg'], round(s['length_deg'], 2)) for s in segs]}")
    check("two per-condition arc sets", len(ana.get("conditions", [])) == 2)
    # union must equal the heavy condition's arc (other condition is full circle)
    heavy_arcs = ana["conditions"][1]["arcs"]
    check("union matches limiting condition",
          len(segs) == 1 and abs(segs[0]["start_deg"] - heavy_arcs[0]["start_deg"]) < 0.2
          and abs(segs[0]["length_deg"] - heavy_arcs[0]["length_deg"]) < 0.2,
          f"union={segs} heavy={heavy_arcs}")

    # 3. slots: one valid (300) and one invalid (180, caused by cond #2)
    st, s1, _ = call(base, "/api/slots", {"theta_g_deg": 300.0})
    check("add valid slot", st == 200 and s1.get("ok"), "")
    st, s2, _ = call(base, "/api/slots", {"theta_g_deg": 180.0})
    check("add invalid slot", st == 200 and s2.get("ok"), "")
    id_bad = s2["slot"]["id"]

    st, ana2, _ = call(base, "/api/analyze", {"conditions": conds, "h_min": h_min}, timeout=180)
    status = {s["theta_g_deg"]: s for s in ana2.get("slot_status", [])}
    check("slot 300 valid", status.get(300.0, {}).get("valid") is True, str(status.get(300.0)))
    bad = status.get(180.0, {})
    check("slot 180 invalid with cause #2",
          bad.get("valid") is False and bad.get("causes") == [1],
          f"causes={bad.get('causes')} details={[(d['index'], d['W'], d['U']) for d in bad.get('cause_details', [])]}")

    # 4. inspect with track seeds at theta=300 (inside feasible arc)
    tracks = [c.get("track", []) for c in ana2["conditions"]]
    seeds = []
    for tr in tracks:
        best = min(tr, key=lambda t: abs(((t["g_deg"] - 300 + 540) % 360) - 180)) if tr else {"eps": None, "beta_deg": None}
        seeds.append({"eps": best["eps"], "beta_deg": best["beta_deg"]})
    t0 = time.time()
    st, ins, dt = call(base, "/api/inspect", {
        "conditions": conds, "h_min": h_min, "theta_g_deg": 300.0,
        "seeds": seeds, "want_field": True, "field_ntheta": 120, "field_nz": 31,
        "field_condition": 1,
    }, timeout=120)
    check("inspect http", st == 200 and ins.get("ok"), f"{dt:.1f}s")
    for c in ins.get("conditions", []):
        check(f"cond#{c['index']} equilibrium residual<=1e-6",
              c.get("converged") and c.get("residual_rel", 1) <= 1e-6,
              f"eps={c.get('epsilon'):.5f} beta={c.get('beta_deg'):.2f} res={c.get('residual_rel'):.2e}")
        check(f"cond#{c['index']} force balance Fy≈W",
              abs(c.get("Fy", 0) - conds[c["index"]]["W"]) <= 1e-6 * conds[c["index"]]["W"],
              f"Fy={c.get('Fy'):.8f} W={conds[c['index']]['W']}")
        check(f"cond#{c['index']} pmax positive and no negative p",
              c.get("pmax", 0) > 0 and c.get("pmin", 0) >= -1e-9,
              f"pmax={c.get('pmax'):.4f} pmin={c.get('pmin'):.2e}")
    f = ins.get("field", {})
    check("pressure field returned", len(f.get("p", [])) == f.get("ntheta", 0) * f.get("nz", 0)
          and f.get("ntheta") == 120, f"dims={f.get('ntheta')}x{f.get('nz')}")
    check("cavitation ranges present for heavy cond",
          len(ins["conditions"][1].get("cavitation", [])) >= 1,
          str([(round(r["start_deg"], 1), round(r["length_deg"], 1)) for r in ins["conditions"][1].get("cavitation", [])]))

    # 5. persistence via GET state
    st, state, _ = call(base, "/api/state", method="GET")
    slots = state.get("state", {}).get("slots", [])
    check("state persists two slots + conditions",
          st == 200 and len(slots) == 2 and len(state["state"].get("conditions", [])) == 2,
          f"slots={[s['theta_g_deg'] for s in slots]}")

    # 6. delete a slot
    st, dele, _ = call(base, f"/api/slots/{id_bad}", method="DELETE")
    check("delete slot", st == 200 and dele.get("ok") and len(dele.get("state", {}).get("slots", [])) == 1, "")

    # 7. invalidation after changing conditions to an impossible heavy set
    heavy = [{"W": 10.0, "U": 0.2}]
    st, ana3, _ = call(base, "/api/analyze", {"conditions": heavy, "h_min": 0.1}, timeout=180)
    check("heavy analyze empty set", st == 200 and ana3.get("ok") and ana3.get("segments") == [],
          f"segs={ana3.get('segments')}")
    rem = ana3.get("slot_status", [])
    check("remaining slot invalidated by new condition",
          all(s["valid"] is False and s["causes"] == [0] for s in rem) and len(rem) == 1,
          str([(s["theta_g_deg"], s["valid"], s["causes"]) for s in rem]))

    if args.report:
        with open(args.report, "w", encoding="utf-8") as f:
            json.dump(report, f, ensure_ascii=False, indent=2)
        print(f"report written: {args.report}")
    print("\nE2E RESULT:", "ALL PASS" if report["ok"] else "FAILURES")
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
