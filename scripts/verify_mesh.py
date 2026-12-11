#!/usr/bin/env python3
"""Mesh-doubling endpoint convergence check for the bearing selector.

Runs the C++ CLI twice on the same operating conditions:
  A) production grids (coarse 180x31, screen 240x41, fine 360x61, scan 1 deg)
  B) every grid doubled   (coarse 360x61, screen 480x81, fine 720x121, scan .5 deg)
and compares the feasible-segment endpoints. The task requires the endpoint
change under mesh doubling to be <= 0.5 deg.

Writes a JSON report and exits non-zero if the criterion fails.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import tempfile
import time


def endpoints(segments):
    """Sorted unique boundary angles (deg, [0,360)) of union segments."""
    out = set()
    for s in segments or []:
        out.add(round(s["start_deg"] % 360.0, 6))
        out.add(round((s["start_deg"] + s["length_deg"]) % 360.0, 6))
    return sorted(out)


def circ_dist(a, b):
    d = abs(a - b) % 360.0
    return min(d, 360.0 - d)


def max_endpoint_shift(a, b):
    """Match each boundary of A to the nearest boundary of B (and vice versa)."""
    if not a and not b:
        return 0.0, []
    if not a or not b:
        return 999.0, [(x, None) for x in (a or b)]
    pairs = []
    worst = 0.0
    for x in a:
        y = min(b, key=lambda z: circ_dist(x, z))
        d = circ_dist(x, y)
        pairs.append((x, y, d))
        worst = max(worst, d)
    for y in b:
        x = min(a, key=lambda z: circ_dist(y, z))
        d = circ_dist(x, y)
        worst = max(worst, d)
    return worst, pairs


def run_cli(cli, req, workdir, tag, threads):
    req_path = os.path.join(workdir, f"mesh_{tag}_req.json")
    out_path = os.path.join(workdir, f"mesh_{tag}_out.json")
    with open(req_path, "w", encoding="utf-8") as f:
        json.dump(req, f)
    env = dict(os.environ)
    t0 = time.time()
    with open(out_path + ".log", "w") as logf:
        proc = subprocess.run([cli, req_path], stdout=open(out_path, "w"),
                              stderr=logf, env=env, timeout=1200)
    dt = time.time() - t0
    if proc.returncode != 0:
        raise RuntimeError(f"CLI {tag} failed rc={proc.returncode}; see {out_path}.log")
    with open(out_path, encoding="utf-8") as f:
        return json.load(f), dt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cli", default=os.environ.get("BEARING_CLI", "/workspace/cpp/build/bearing_cli"))
    ap.add_argument("--workdir", default=os.environ.get("SOLO_CHECK_OUTPUT_DIR", tempfile.gettempdir()) + "/mesh_verify")
    ap.add_argument("--report", default="/workspace/verification/evidence/mesh_report.json")
    ap.add_argument("--threads", type=int, default=2)
    args = ap.parse_args()
    os.makedirs(args.workdir, exist_ok=True)
    os.makedirs(os.path.dirname(args.report), exist_ok=True)

    conds = [{"W": 2.0, "U": 1.0}, {"W": 4.0, "U": 0.5}]
    base = {"mode": "analyze", "h_min": 0.1, "conditions": conds}

    req_a = dict(base)
    req_a["config"] = {
        "coarse_ntheta": 180, "coarse_nz": 31, "screen_ntheta": 240, "screen_nz": 41,
        "fine_ntheta": 480, "fine_nz": 81, "scan_step_deg": 1.0,
        "endpoint_tol_deg": 0.05, "threads": args.threads,
    }
    req_b = dict(base)
    req_b["config"] = {
        "coarse_ntheta": 360, "coarse_nz": 61, "screen_ntheta": 480, "screen_nz": 81,
        "fine_ntheta": 960, "fine_nz": 161, "scan_step_deg": 0.5,
        "endpoint_tol_deg": 0.025, "threads": args.threads,
    }

    print("[mesh] running production grid A ...", flush=True)
    a, ta = run_cli(args.cli, req_a, args.workdir, "A", args.threads)
    print(f"[mesh] A done in {ta:.1f}s segments={a.get('segments')}", flush=True)
    print("[mesh] running doubled grid B ...", flush=True)
    b, tb = run_cli(args.cli, req_b, args.workdir, "B", args.threads)
    print(f"[mesh] B done in {tb:.1f}s segments={b.get('segments')}", flush=True)

    ea = endpoints(a.get("segments"))
    eb = endpoints(b.get("segments"))
    shift, pairs = max_endpoint_shift(ea, eb)

    per_cond = []
    for ca, cb in zip(a.get("conditions", []), b.get("conditions", [])):
        pa = endpoints(ca.get("arcs"))
        pb = endpoints(cb.get("arcs"))
        sh, pp = max_endpoint_shift(pa, pb)
        per_cond.append({"index": ca["index"], "W": ca["W"], "U": ca["U"],
                         "endpoints_A": pa, "endpoints_B": pb, "max_shift_deg": sh,
                         "pairs": pp})

    report = {
        "criterion_deg": 0.5,
        "max_union_endpoint_shift_deg": shift,
        "union_endpoints_A": ea, "union_endpoints_B": eb, "pairs": pairs,
        "per_condition": per_cond,
        "timing_s": {"A": round(ta, 1), "B": round(tb, 1)},
        "segments_A": a.get("segments"), "segments_B": b.get("segments"),
        "pass": shift <= 0.5 and all(c["max_shift_deg"] <= 0.5 for c in per_cond),
    }
    with open(args.report, "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=2)
    print(json.dumps({"max_union_shift": shift, "per_cond": [(c["index"], round(c["max_shift_deg"], 3)) for c in per_cond],
                      "pass": report["pass"]}, ensure_ascii=False, indent=2))
    print("report:", args.report)
    return 0 if report["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
