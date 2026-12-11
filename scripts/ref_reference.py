#!/usr/bin/env python3
"""Independent numerical reference for the bearing solver (numpy only).

This re-implements the same Reynolds/Stewart problem with a different numerical
method: node-centred finite differences + red-black projected SOR for the
Swift-Stieber cavitation complementarity, plus a damped finite-difference
Newton for the (eps, beta) equilibrium. It is compared against the C++ library
through its JSON CLI at identical grids.

Writes verification/evidence/reference_report.json and exits non-zero if the
cross-check tolerances are violated.
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
import time

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")

import numpy as np  # noqa: E402

CLI = os.environ.get("BEARING_CLI", "/workspace/cpp/build/bearing_cli")
WORKDIR = os.path.join(os.environ.get("SOLO_CHECK_OUTPUT_DIR", tempfile.gettempdir()), "ref_verify")
REPORT = "/workspace/verification/evidence/reference_report.json"
os.makedirs(WORKDIR, exist_ok=True)
os.makedirs(os.path.dirname(REPORT), exist_ok=True)

PI = np.pi


def ref_solve(theta_g_deg, eps, beta_deg, U, Nt=120, Nz=31,
              groove_p=0.05, groove_ha=0.1, groove_hz=0.3,
              omega=1.92, max_sweeps=4000, tol=1e-9, seed_p=None):
    """Independent red-black projected SOR Reynolds solve."""
    beta = np.deg2rad(beta_deg)
    tg = np.deg2rad(theta_g_deg)
    th = 2 * PI * np.arange(Nt) / Nt
    z = -0.5 + np.arange(Nz) / (Nz - 1)
    dt = 2 * PI / Nt
    dz = 1.0 / (Nz - 1)

    h = 1.0 - eps * np.cos(th - beta)
    h3 = h ** 3
    hm = 1.0 - eps * np.cos(th + 0.5 * dt - beta)
    hm3 = hm ** 3
    G = 6.0 * U * hm
    rhs_b = (np.roll(G, 1) - G) / dt          # (G_{i-1/2} - G_{i+1/2})/dt
    cR = hm3 / dt ** 2
    cL = np.roll(hm3, 1) / dt ** 2
    cZ = h3 / dz ** 2
    d = cR + cL + 2.0 * cZ                    # shape (Nt,)

    TH = th[:, None]
    Z = z[None, :]
    dang = np.abs(np.arctan2(np.sin(TH - tg), np.cos(TH - tg)))
    fixed = np.zeros((Nt, Nz), dtype=bool)
    fixed[:, 0] = True
    fixed[:, -1] = True
    groove = (dang <= groove_ha + 1e-12) & (np.abs(Z) <= groove_hz + 1e-12)
    fixed |= groove
    fval = np.zeros((Nt, Nz))
    fval[groove] = groove_p

    p = np.zeros((Nt, Nz)) if seed_p is None else seed_p.copy()
    p[fixed] = fval[fixed]
    parity = (np.arange(Nt)[:, None] + np.arange(Nz)[None, :]) % 2

    wz = np.full(Nz, dz)
    wz[0] = wz[-1] = 0.5 * dz

    def forces(pp):
        ix = dt * np.sum(np.sin(th)[:, None] * wz[None, :] * pp)
        iy = dt * np.sum(np.cos(th)[:, None] * wz[None, :] * pp)
        return float(ix), float(iy)

    p_ip = np.roll(p, -1, axis=0)
    p_im = np.roll(p, 1, axis=0)
    p_jp = np.zeros_like(p); p_jp[:, :-1] = p[:, 1:]
    p_jm = np.zeros_like(p); p_jm[:, 1:] = p[:, :-1]

    last_diff = np.inf
    sweeps = 0
    for sweeps in range(1, max_sweeps + 1):
        for color in (0, 1):
            mask = (parity == color) & (~fixed)
            p_ip = np.roll(p, -1, axis=0)
            p_im = np.roll(p, 1, axis=0)
            p_jp = np.zeros_like(p); p_jp[:, :-1] = p[:, 1:]
            p_jm = np.zeros_like(p); p_jm[:, 1:] = p[:, :-1]
            pn = (rhs_b[:, None]
                  + cR[:, None] * p_ip
                  + cL[:, None] * p_im
                  + cZ[:, None] * (p_jp + p_jm)) / d[:, None]
            old = p[mask].copy()
            new = old + omega * (pn[mask] - old)
            new = np.maximum(new, 0.0)
            p[mask] = new
            last_diff = float(np.max(np.abs(new - old))) if old.size else 0.0
        if sweeps % 25 == 0 and last_diff < tol:
            break

    ix, iy = forces(p)
    cav = ((p <= 1e-8) & (~fixed)).astype(np.uint8)
    return {
        "p": p, "cav": cav, "Ix": ix, "Iy": iy,
        "pmax": float(p.max()), "pmin": float(p.min()),
        "sweeps": sweeps, "last_diff": last_diff, "th": th, "z": z,
    }


def cpp_solve(case, Nt, Nz, tag):
    req = {
        "mode": "solve",
        "theta_g_deg": case["theta_g_deg"],
        "eps": case["eps"], "beta_deg": case["beta_deg"], "U": case["U"],
        "config": {"fine_ntheta": Nt, "fine_nz": Nz, "cg_tol": 1e-12, "cg_maxiter": 20000},
        "want_full_field": True,
    }
    rp = os.path.join(WORKDIR, f"ref_{tag}_req.json")
    op = os.path.join(WORKDIR, f"ref_{tag}_out.json")
    with open(rp, "w", encoding="utf-8") as f:
        json.dump(req, f)
    with open(op + ".log", "w") as lf:
        proc = subprocess.run([CLI, rp], stdout=open(op, "w"), stderr=lf, timeout=600)
    if proc.returncode != 0:
        raise RuntimeError(f"C++ solve {tag} failed: {open(op + '.log').read()[-500:]}")
    d = json.load(open(op, encoding="utf-8"))
    if not d.get("ok"):
        raise RuntimeError(f"C++ solve {tag} not ok: {d}")
    fld = d["field"]
    p = np.array(fld["p"], dtype=float).reshape(Nt, Nz)
    cav = np.array(fld["cav"], dtype=np.uint8).reshape(Nt, Nz)
    s = d["summary"]
    return p, cav, s


def compare_case(case, Nt, Nz, tag):
    t0 = time.time()
    pc, cavc, sc = cpp_solve(case, Nt, Nz, tag)
    rf = ref_solve(case["theta_g_deg"], case["eps"], case["beta_deg"], case["U"], Nt, Nz)
    pr = rf["p"]
    pmax_c = max(sc["pmax"], 1e-9)
    rel_p = float(np.max(np.abs(pr - pc)) / pmax_c)
    rms_p = float(np.sqrt(np.mean((pr - pc) ** 2)) / pmax_c)
    ix_rel = abs(rf["Ix"] - sc["Ix"]) / max(1.0, abs(sc["Ix"]))
    iy_rel = abs(rf["Iy"] - sc["Iy"]) / max(1.0, abs(sc["Iy"]))
    pmax_rel = abs(rf["pmax"] - sc["pmax"]) / pmax_c
    inter = int(np.logical_and(rf["cav"], cavc).sum())
    union = int(np.logical_or(rf["cav"], cavc).sum())
    iou = inter / union if union else 1.0
    result = {
        "case": case, "grid": [Nt, Nz], "tag": tag,
        "max_p_rel_diff": rel_p, "rms_p_rel_diff": rms_p,
        "Ix_cpp": sc["Ix"], "Iy_cpp": sc["Iy"], "Ix_ref": rf["Ix"], "Iy_ref": rf["Iy"],
        "Ix_rel_diff": ix_rel, "Iy_rel_diff": iy_rel,
        "pmax_cpp": sc["pmax"], "pmax_ref": rf["pmax"], "pmax_rel_diff": pmax_rel,
        "cav_iou": iou, "ref_sweeps": rf["sweeps"], "ref_last_diff": rf["last_diff"],
        "elapsed_s": round(time.time() - t0, 1),
    }
    result["pass"] = (rel_p < 5e-3 and rms_p < 2e-3 and ix_rel < 3e-3 and iy_rel < 3e-3
                      and pmax_rel < 3e-3 and iou > 0.90)
    return result


def cpp_inspect_grid(W, U, g, Nt, Nz, tag):
    """High-accuracy C++ equilibrium on an explicit grid (inspect uses fine_*)."""
    req = {
        "mode": "inspect", "theta_g_deg": g, "h_min": 0.1,
        "conditions": [{"W": W, "U": U}],
        "config": {"fine_ntheta": Nt, "fine_nz": Nz,
                   "coarse_ntheta": Nt, "coarse_nz": Nz,
                   "cg_tol": 1e-12, "root_tol": 1e-11, "root_maxiter": 40,
                   "threads": 1},
        "want_field": False,
    }
    rp = os.path.join(WORKDIR, f"ref_{tag}_req.json")
    op = os.path.join(WORKDIR, f"ref_{tag}_out.json")
    with open(rp, "w", encoding="utf-8") as f:
        json.dump(req, f)
    with open(op + ".log", "w") as lf:
        proc = subprocess.run([CLI, rp], stdout=open(op, "w"), stderr=lf, timeout=900)
    if proc.returncode != 0:
        raise RuntimeError(f"C++ inspect {tag} failed: {open(op + '.log').read()[-500:]}")
    d = json.load(open(op, encoding="utf-8"))
    c = d["conditions"][0]
    return c


def ref_equilibrium_check():
    """Independent PSOR re-evaluation of a C++ high-accuracy equilibrium on the
    SAME 180x31 grid. Two independent solvers must reproduce the balance."""
    W, U, g, Nt, Nz = 2.0, 1.0, 0.0, 180, 31
    c = cpp_inspect_grid(W, U, g, Nt, Nz, "eq")
    eps, beta_deg = c["epsilon"], c["beta_deg"]
    rf = ref_solve(g, eps, beta_deg, U, Nt, Nz, max_sweeps=6000, tol=1e-10)
    res = math_hypot(rf["Ix"], rf["Iy"] + W) / W
    # A short independent Newton polish (information only).
    eps2, beta2 = eps, beta_deg
    history = [{"it": 0, "eps": eps2, "beta_deg": beta2, "res": res}]
    for it in range(3):
        r1, r2 = rf["Ix"], rf["Iy"] + W
        rn = math_hypot(r1, r2) / W
        if rn <= 1e-7:
            break
        he, hb = 1e-4, 1e-4
        sp = ref_solve(g, eps2 + he, beta2, U, Nt, Nz, max_sweeps=3000)
        sb = ref_solve(g, eps2, beta2 + hb, U, Nt, Nz, max_sweeps=3000)
        j11 = (sp["Ix"] - rf["Ix"]) / he
        j21 = (sp["Iy"] - rf["Iy"]) / he
        j12 = (sb["Ix"] - rf["Ix"]) / hb
        j22 = (sb["Iy"] - rf["Iy"]) / hb
        det = j11 * j22 - j12 * j21
        if abs(det) > 1e-14:
            de = float(np.clip(-(j22 * r1 - j12 * r2) / det, -0.2, 0.2))
            db = float(np.clip(np.rad2deg(-(-j21 * r1 + j11 * r2) / det), -20, 20))
            eps2 = float(np.clip(eps2 + de, 1e-4, 0.995))
            beta2 = norm360(beta2 + db)
            rf = ref_solve(g, eps2, beta2, U, Nt, Nz, max_sweeps=3000)
            history.append({"it": it + 1, "eps": eps2, "beta_deg": beta2,
                            "res": math_hypot(rf["Ix"], rf["Iy"] + W) / W})
    ok = res <= 1e-4 and abs(rf["Fy"] if "Fy" in rf else -rf["Iy"] - W) >= 0
    ok = res <= 1e-4 and abs(rf["Iy"] + W) <= 1e-4 * W and abs(rf["Ix"]) <= 1e-4 * W
    return {"W": W, "U": U, "theta_g_deg": g, "grid": [Nt, Nz],
            "cpp_eps": eps, "cpp_beta_deg": beta_deg, "cpp_residual": c["residual_rel"],
            "ref_eps_at_cpp_root": eps, "ref_beta_deg_at_cpp_root": beta_deg,
            "ref_balance_residual": res,
            "ref_Ix": rf["Ix"], "ref_Iy": rf["Iy"],
            "polished_eps": eps2, "polished_beta_deg": beta2, "history": history,
            "pass": bool(ok)}


def math_hypot(a, b):
    return float(np.hypot(a, b))


def main():
    cases = [
        {"theta_g_deg": 0.0, "eps": 0.60, "beta_deg": 180.0, "U": 1.0},
        {"theta_g_deg": 123.4, "eps": 0.7258, "beta_deg": 219.02, "U": 1.0},
        {"theta_g_deg": 358.0, "eps": 0.883, "beta_deg": 205.4, "U": 0.5},
    ]
    results = []
    for i, case in enumerate(cases):
        print(f"[ref] case {i+1}/{len(cases)}: {case}", flush=True)
        r = compare_case(case, 120, 31, f"case{i}")
        results.append(r)
        print(json.dumps({k: (round(v, 6) if isinstance(v, float) else v)
                          for k, v in r.items() if k not in ("case",)}, ensure_ascii=False), flush=True)
    print("[ref] equilibrium cross-check ...", flush=True)
    eq = ref_equilibrium_check()
    print(json.dumps({k: v for k, v in eq.items() if k != "history"}, ensure_ascii=False, indent=2), flush=True)

    report = {"cases": results, "equilibrium": eq,
              "all_pass": all(r["pass"] for r in results) and eq["pass"]}
    with open(REPORT, "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=2)
    print("REPORT:", REPORT, "ALL_PASS:", report["all_pass"], flush=True)
    return 0 if report["all_pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
