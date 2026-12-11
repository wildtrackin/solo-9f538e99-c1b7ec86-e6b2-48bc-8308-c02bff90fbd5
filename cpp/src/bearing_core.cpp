// Core bearing solver implementation.
#include "bearing_core.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <numeric>
#include <queue>
#include <sstream>
#include <thread>
#include <cstdio>
#include <cstdlib>

namespace bearing {

using clk = std::chrono::steady_clock;
static double msSince(clk::time_point t0) {
    return std::chrono::duration<double, std::milli>(clk::now() - t0).count();
}

// Run fn(i) for i in [0,n) on a bounded worker pool (conditions are the
// independent unit of parallelism; the pool honours cgroup CPU quotas).
template <class F>
void parallelFor(int n, int workers, F fn) {
    if (n <= 0) return;
    workers = std::max(1, std::min(workers, n));
    std::atomic<int> next{0};
    std::vector<std::thread> pool;
    pool.reserve((size_t)workers);
    for (int w = 0; w < workers; ++w) {
        pool.emplace_back([&]() {
            for (;;) {
                int i = next.fetch_add(1, std::memory_order_relaxed);
                if (i >= n) break;
                fn(i);
            }
        });
    }
    for (auto& t : pool) t.join();
}

double wrapPi(double a) {
    const double PI = 3.14159265358979323846;
    while (a > PI) a -= 2.0 * PI;
    while (a < -PI) a += 2.0 * PI;
    return a;
}
double degToRad(double d) { return d * 3.14159265358979323846 / 180.0; }
double radToDeg(double r) { return r * 180.0 / 3.14159265358979323846; }
double circDistDeg(double a, double b) {
    double d = std::fmod(std::fabs(a - b), 360.0);
    return std::min(d, 360.0 - d);
}

std::vector<CavRegion> extractCavRegions(const PressureSolution& S);

// ---------------------------------------------------------------------------
// Pressure solve: node-centred finite difference / finite volume discretisation
// of the Reynolds equation, with Dirichlet boundaries (z ends + supply groove)
// and a Swift-Stieber cavitation obstacle solved by an active-set method with
// Jacobi-preconditioned conjugate gradients on the SPD free system.
// ---------------------------------------------------------------------------
PressureSolution solvePressure(const Config& cfg,
                               double theta_g_rad, double eps, double beta, double U,
                               int ntheta, int nz,
                               const double* p_init,
                               const unsigned char* cav_hint,
                               int* cg_iter_out,
                               double cg_tol_override) {
    PressureSolution S;
    S.ok = false;
    auto t0 = clk::now();
    if (ntheta < 12 || nz < 5 || eps < 0.0 || eps > 0.999999 || U <= 0.0) {
        S.elapsed_ms = msSince(t0);
        return S;
    }
    eps = std::max(0.0, std::min(0.999999, eps));

    const double PI = 3.14159265358979323846;
    const double dt = 2.0 * PI / ntheta;
    const double dz = 1.0 / (nz - 1);
    S.ntheta = ntheta; S.nz = nz; S.dt = dt; S.dz = dz;
    S.theta_g = theta_g_rad; S.eps = eps; S.beta = beta; S.U = U;
    S.theta.resize(ntheta);
    S.z.resize(nz);
    for (int i = 0; i < ntheta; ++i) S.theta[i] = i * dt;
    for (int j = 0; j < nz; ++j) S.z[j] = -0.5 + j * dz;

    const int N = ntheta * nz;
    const double grooveHalfA = cfg.groove_half_angle;
    const double grooveHalfZ = cfg.groove_half_z;
    const double grooveP = cfg.groove_p;

    // Geometry coefficients.
    std::vector<double> h3(ntheta), hm3(ntheta), rhsB(ntheta);
    std::vector<double> G(ntheta);
    for (int i = 0; i < ntheta; ++i) {
        double th = S.theta[i];
        double h = 1.0 - eps * std::cos(th - beta);
        h3[i] = h * h * h;
        double hm = th + 0.5 * dt; // face i+1/2 (periodic cos handles wrap)
        double hmid = 1.0 - eps * std::cos(hm - beta);
        hm3[i] = hmid * hmid * hmid;
        G[i] = 6.0 * U * hmid;
    }
    for (int i = 0; i < ntheta; ++i) {
        int im = (i - 1 + ntheta) % ntheta;
        // K p = b with b = (G_{i-1/2} - G_{i+1/2}) / dt  (= -RHS of Lp=f).
        rhsB[i] = (G[im] - G[i]) / dt;
    }

    // Dirichlet mask: z ends (p=0) and supply groove rectangle (p=grooveP).
    std::vector<unsigned char> fixed(N, 0), cav(N, 0);
    std::vector<double> fixedVal(N, 0.0), p(N, 0.0);
    for (int i = 0; i < ntheta; ++i) {
        double dAng = std::fabs(wrapPi(S.theta[i] - theta_g_rad));
        bool inGrooveTheta = dAng <= grooveHalfA + 1e-12;
        for (int j = 0; j < nz; ++j) {
            int id = i * nz + j;
            if (j == 0 || j == nz - 1) {
                fixed[id] = 1; fixedVal[id] = 0.0;
            } else if (inGrooveTheta && std::fabs(S.z[j]) <= grooveHalfZ + 1e-12) {
                fixed[id] = 1; fixedVal[id] = grooveP;
            }
        }
    }

    if (p_init) {
        for (int id = 0; id < N; ++id) p[id] = p_init[id];
    }
    if (cav_hint) {
        for (int id = 0; id < N; ++id) cav[id] = cav_hint[id] ? 1 : 0;
    }
    for (int id = 0; id < N; ++id) if (fixed[id]) { p[id] = fixedVal[id]; cav[id] = 0; }

    std::vector<int> fidx(N, -1);
    std::vector<int> freeIds;
    std::vector<double> diag, bfree, x, v, Av, r, zc, pdir;
    int totalCg = 0;

    auto rowK = [&](int id, const std::vector<double>& vfree, double& kp) {
        int i = id / nz, j = id % nz;
        int ip = (i + 1) % ntheta, im = (i - 1 + ntheta) % ntheta;
        int idR = ip * nz + j, idL = im * nz + j;
        int idU = id + 1, idD = id - 1; // free rows never touch j=0/nz-1
        auto valAt = [&](int nid) -> double {
            int fi = fidx[nid];
            return fi >= 0 ? vfree[fi] : p[nid];
        };
        double pR = valAt(idR), pL = valAt(idL);
        double pU = valAt(idU), pD = valAt(idD);
        double aR = hm3[i], aL = hm3[im];
        kp = (aR * (p[id] - pR) + aL * (p[id] - pL)) / (dt * dt)
           + h3[i] * ((p[id] - pU) + (p[id] - pD)) / (dz * dz);
    };

    const double negTol = 1e-10;
    const double relRelease = 1e-8; // relative to diagonal scale
    const double cgTol = cg_tol_override > 0.0 ? cg_tol_override : cfg.cg_tol;
    bool dbg = std::getenv("BEARING_DEBUG") != nullptr;

    for (int outer = 0; outer < 30; ++outer) {
        freeIds.clear();
        for (int id = 0; id < N; ++id) {
            fidx[id] = -1;
            if (!fixed[id] && !cav[id]) {
                fidx[id] = (int)freeIds.size();
                freeIds.push_back(id);
            }
        }
        int nf = (int)freeIds.size();
        if (nf == 0) break;

        diag.assign(nf, 0.0);
        x.assign(nf, 0.0);
        std::vector<double> rhs(nf);
        std::vector<int> rp(nf + 1);
        std::vector<int> ci; ci.reserve((size_t)nf * 5);
        std::vector<double> cv; cv.reserve((size_t)nf * 5);
        for (int k = 0; k < nf; ++k) {
            int id = freeIds[k];
            int i = id / nz, j = id % nz;
            int im = (i - 1 + ntheta) % ntheta;
            double cR = hm3[i] / (dt * dt);
            double cL = hm3[im] / (dt * dt);
            double cZ = h3[i] / (dz * dz);
            double d = cR + cL + 2.0 * cZ;
            diag[k] = d;
            rhs[k] = rhsB[i];
            x[k] = p[id]; // warm start
            rp[k] = (int)ci.size();
            ci.push_back(k); cv.push_back(d); // diagonal first
            // K row = d p_id - sum c p_nb; free neighbours become matrix
            // entries, constrained (Dirichlet/cav) values move to the RHS.
            auto addNeighbor = [&](int nid, double c) {
                int fi = fidx[nid];
                if (fi >= 0) { ci.push_back(fi); cv.push_back(-c); }
                else { rhs[k] += c * p[nid]; }
            };
            int idR = ((i + 1) % ntheta) * nz + j;
            int idL = im * nz + j;
            addNeighbor(idR, cR);
            addNeighbor(idL, cL);
            addNeighbor(id + 1, cZ);
            addNeighbor(id - 1, cZ);
        }
        rp[nf] = (int)ci.size();

        auto csrMatvec = [&](const std::vector<double>& vv, std::vector<double>& out) {
            out.assign(nf, 0.0);
            for (int k = 0; k < nf; ++k) {
                double s = 0.0;
                for (int q = rp[k]; q < rp[k + 1]; ++q) s += cv[q] * vv[ci[q]];
                out[k] = s;
            }
        };

        Av.resize(nf);
        csrMatvec(x, Av);
        r.resize(nf);
        double bnorm = 0.0;
        for (int k = 0; k < nf; ++k) { r[k] = rhs[k] - Av[k]; bnorm += rhs[k] * rhs[k]; }
        bnorm = std::sqrt(bnorm);

        zc.resize(nf); pdir.resize(nf);
        double rz = 0.0;
        for (int k = 0; k < nf; ++k) { zc[k] = r[k] / diag[k]; pdir[k] = zc[k]; rz += r[k] * zc[k]; }

        double rnorm0 = std::sqrt(std::accumulate(r.begin(), r.end(), 0.0,
                                                  [](double a, double b){ return a + b*b; }));
        double tolAbs = cgTol * std::max(1.0, bnorm);
        int it = 0;
        for (; it < cfg.cg_maxiter; ++it) {
            double rn = 0.0;
            for (double rr : r) rn += rr * rr;
            rn = std::sqrt(rn);
            if (rn <= tolAbs || rn <= 1e-14 * std::max(1.0, rnorm0)) break;
            csrMatvec(pdir, Av);
            double pAp = 0.0;
            for (int k = 0; k < nf; ++k) pAp += pdir[k] * Av[k];
            if (std::fabs(pAp) < 1e-30) break;
            double alpha = rz / pAp;
            double rzNew = 0.0;
            for (int k = 0; k < nf; ++k) {
                x[k] += alpha * pdir[k];
                r[k] -= alpha * Av[k];
                zc[k] = r[k] / diag[k];
                rzNew += r[k] * zc[k];
            }
            double betaCg = rzNew / std::max(1e-300, rz);
            for (int k = 0; k < nf; ++k) pdir[k] = zc[k] + betaCg * pdir[k];
            rz = rzNew;
        }
        totalCg += it;
        double rnFinal = 0.0;
        for (double rr : r) rnFinal += rr * rr;
        rnFinal = std::sqrt(rnFinal);
        if (dbg) std::fprintf(stderr,
            "[solve] outer=%d nf=%d cg_it=%d rn0=%.3e rnFinal=%.3e tol=%.3e bnorm=%.3e\n",
            outer, nf, it, rnorm0, rnFinal, tolAbs, bnorm);
        for (int k = 0; k < nf; ++k) p[freeIds[k]] = x[k];

        // Active-set updates: add negative free nodes; release KKT-negative
        // cavitation nodes (Swift-Stieber free boundary, gradient continuity).
        bool changed = false;
        int nAdd = 0, nRel = 0, nNeg = 0;
        double minP = 1e300;
        for (int k = 0; k < nf; ++k) {
            int id = freeIds[k];
            minP = std::min(minP, p[id]);
            if (p[id] < -negTol) { cav[id] = 1; changed = true; ++nAdd; ++nNeg; }
        }
        // KKT release pass for active cavitation nodes: multiplier
        // mu = (Kp - b)_i; a negative multiplier means the zero bound is
        // over-active and the node should return to the free set.
        for (int id = 0; id < N; ++id) if (cav[id]) p[id] = 0.0;
        std::vector<double> curFree(nf);
        for (int k = 0; k < nf; ++k) curFree[k] = p[freeIds[k]];
        for (int id = 0; id < N; ++id) {
            if (!cav[id] || fixed[id]) continue;
            int i = id / nz;
            double kp;
            // Active node value is zero; evaluate its row with current free
            // values and constrained neighbour values from p[].
            rowK(id, curFree, kp);
            double mu = kp - rhsB[i];
            int imu = (i - 1 + ntheta) % ntheta;
            double dnode = (hm3[i] + hm3[imu]) / (dt * dt) + 2.0 * h3[i] / (dz * dz);
            double noise = relRelease * dnode * std::max(1.0, std::fabs(cfg.groove_p));
            if (mu < -noise) { cav[id] = 0; changed = true; ++nRel; }
        }
        int cavTotal = 0;
        for (int id = 0; id < N; ++id) if (cav[id]) ++cavTotal;
        if (dbg) std::fprintf(stderr,
            "[solve]   add=%d release=%d minFreeP=%.3e cavTotal=%d changed=%d\n",
            nAdd, nRel, minP, cavTotal, (int)changed);
        if (!changed) break;
    }

    // Finalise pressure array and cavitation mask.
    S.p.assign(N, 0.0);
    S.cav.assign(N, 0);
    double pmax = -1e300, pmin = 1e300;
    for (int id = 0; id < N; ++id) {
        double pv = p[id];
        if (cav[id] && !fixed[id]) pv = 0.0;
        S.p[id] = pv;
        S.cav[id] = (cav[id] && !fixed[id]) ? 1 : 0;
        pmax = std::max(pmax, pv);
        pmin = std::min(pmin, pv);
    }
    S.pmax = pmax; S.pmin = pmin;
    S.cg_iters = totalCg;
    if (cg_iter_out) *cg_iter_out = totalCg;

    // Force integrals with periodic-theta / trapezoid-z weights.
    std::vector<double> wz(nz, dz);
    wz[0] = 0.5 * dz; wz[nz - 1] = 0.5 * dz;
    double Ix = 0.0, Iy = 0.0;
    for (int i = 0; i < ntheta; ++i) {
        double st = std::sin(S.theta[i]), ct = std::cos(S.theta[i]);
        double rowX = 0.0, rowY = 0.0;
        for (int j = 0; j < nz; ++j) {
            double w = wz[j];
            double pv = S.p[i * nz + j];
            rowX += w * pv * st;
            rowY += w * pv * ct;
        }
        Ix += dt * rowX;
        Iy += dt * rowY;
    }
    S.Ix = Ix; S.Iy = Iy;
    S.Fx = -Ix; S.Fy = -Iy; // force on the journal
    S.regions = extractCavRegions(S);
    S.elapsed_ms = msSince(t0);
    S.ok = true;
    return S;
}

// ---------------------------------------------------------------------------
// Cavitation connected components -> circular arc + z bounding ranges.
// ---------------------------------------------------------------------------
std::vector<CavRegion> extractCavRegions(const PressureSolution& S) {
    std::vector<CavRegion> out;
    int nt = S.ntheta, nz = S.nz, N = nt * nz;
    std::vector<unsigned char> seen(N, 0);
    for (int start = 0; start < N; ++start) {
        if (!S.cav[start] || seen[start]) continue;
        std::queue<int> q;
        q.push(start); seen[start] = 1;
        std::vector<int> members;
        double sx = 0, sy = 0, zmin = 1e9, zmax = -1e9;
        long long count = 0;
        while (!q.empty()) {
            int id = q.front(); q.pop();
            members.push_back(id);
            int i = id / nz, j = id % nz;
            sx += std::sin(S.theta[i]); sy += std::cos(S.theta[i]);
            zmin = std::min(zmin, S.z[j]); zmax = std::max(zmax, S.z[j]);
            ++count;
            int neigh[4] = { id - 1, id + 1, (i == 0 ? (nt - 1) * nz + j : id - nz),
                             (i == nt - 1 ? j : id + nz) };
            for (int nid : neigh) {
                if (nid < 0 || nid >= N) continue;
                // z neighbours must stay in same theta row (id±1 crossing j boundary)
                if ((nid == id - 1 && j == 0) || (nid == id + 1 && j == nz - 1)) continue;
                if (S.cav[nid] && !seen[nid]) { seen[nid] = 1; q.push(nid); }
            }
        }
        double at = std::atan2(sx, sy); // angle whose unit vector is mean (sin,cos)
        double lo = 1e9, hi = -1e9;
        for (int id : members) {
            int i = id / nz;
            double rel = wrapPi(S.theta[i] - at);
            lo = std::min(lo, rel); hi = std::max(hi, rel);
        }
        CavRegion r;
        double startDeg = std::fmod(radToDeg(wrapPi(at + lo)) + 360.0, 360.0);
        double lenDeg = radToDeg(hi - lo);
        if (lenDeg < 0) lenDeg = 0;
        if (lenDeg > 360.0) lenDeg = 360.0;
        r.start_deg = startDeg;
        r.length_deg = lenDeg;
        r.z_lo = zmin; r.z_hi = zmax;
        r.nodes = (int)count;
        r.area = count * S.dt * S.dz;
        out.push_back(r);
    }
    std::sort(out.begin(), out.end(), [](const CavRegion& a, const CavRegion& b) {
        return a.area > b.area;
    });
    return out;
}

// ---------------------------------------------------------------------------
// Equilibrium solve: damped finite-difference Newton on (eps,beta).
// Residuals are the raw radial integrals: R = [Ix, Iy + W]
// (we require Ix=0 and Iy=-W so that the journal film force -I = (0,W)).
// ---------------------------------------------------------------------------
namespace {

struct NewtonOut {
    Equilibrium eq;
};

Equilibrium runNewton(const Config& cfg, const Condition& cond, double g,
                      int nt, int nz, double eps0, double beta0,
                      double rootTol, int maxIter,
                      const std::vector<double>* warmP = nullptr,
                      const std::vector<unsigned char>* warmCav = nullptr,
                      double cgTol = -1.0) {
    Equilibrium eq;
    eq.eps_cap = cfg.eps_hard_max;
    std::vector<double> wp;
    std::vector<unsigned char> wc;
    if (warmP && (int)warmP->size() == nt * nz) wp = *warmP;
    if (warmCav && (int)warmCav->size() == nt * nz) wc = *warmCav;

    auto eval = [&](double e, double b) -> PressureSolution {
        return solvePressure(cfg, g, e, b, cond.U, nt, nz,
                            wp.empty() ? nullptr : wp.data(),
                            wc.empty() ? nullptr : wc.data(),
                            nullptr, cgTol);
    };

    double e = eps0, b = beta0;
    PressureSolution cur = eval(e, b);
    if (!cur.ok) { eq.residual_rel = 1e9; return eq; }
    wp = cur.p; wc = cur.cav;

    auto resOf = [&](const PressureSolution& s) {
        return std::pair<double,double>{ s.Ix, s.Iy + cond.W };
    };

    for (int it = 0; it <= maxIter; ++it) {
        auto [r1, r2] = resOf(cur);
        double rn = std::hypot(r1, r2);
        eq.eps = e; eq.beta = b; eq.sol = cur;
        eq.residual_rel = rn / std::max(1e-300, cond.W);
        eq.newton_iters = it;
        if (eq.residual_rel <= rootTol) { eq.converged = true; return eq; }
        if (it == maxIter) break;

        bool central = eq.residual_rel < 1e-4;
        double he = central ? 1e-5 : 1e-4;
        double hb = central ? 1e-5 : 1e-4;
        auto sp = eval(e + he, b); wp = sp.p; wc = sp.cav;
        auto sm = central ? eval(e - he, b) : PressureSolution{};
        if (central) { wp = sm.p; wc = sm.cav; }
        auto sb = eval(e, b + hb); wp = sb.p; wc = sb.cav;
        auto sbm = central ? eval(e, b - hb) : PressureSolution{};
        if (central) { wp = sbm.p; wc = sbm.cav; }

        double j11, j21, j12, j22;
        if (central) {
            j11 = (sp.Ix - sm.Ix) / (2 * he);
            j21 = (sp.Iy - sm.Iy) / (2 * he);
            j12 = (sb.Ix - sbm.Ix) / (2 * hb);
            j22 = (sb.Iy - sbm.Iy) / (2 * hb);
        } else {
            j11 = (sp.Ix - cur.Ix) / he;
            j21 = (sp.Iy - cur.Iy) / he;
            j12 = (sb.Ix - cur.Ix) / hb;
            j22 = (sb.Iy - cur.Iy) / hb;
        }
        double det = j11 * j22 - j12 * j21;
        if (!std::isfinite(det) || std::fabs(det) < 1e-14) break;
        double de = -(j22 * r1 - j12 * r2) / det;
        double db = -(-j21 * r1 + j11 * r2) / det;
        // Limit wild steps.
        double maxDe = 0.25, maxDb = 0.6;
        if (std::fabs(de) > maxDe) de = std::copysign(maxDe, de);
        if (std::fabs(db) > maxDb) db = std::copysign(maxDb, db);

        double lambda = 1.0;
        bool accepted = false;
        PressureSolution trial;
        double te = e, tb = b;
        for (int ls = 0; ls < 8; ++ls) {
            te = e + lambda * de;
            tb = b + lambda * db;
            if (te < 1e-4) { lambda *= 0.5; continue; }
            if (te > 0.995) { lambda *= 0.5; continue; }
            PressureSolution st = eval(te, tb);
            double rn2 = std::hypot(st.Ix, st.Iy + cond.W);
            if (rn2 < rn * (1.0 - 1e-4) || rn2 / cond.W <= rootTol) {
                accepted = true; trial = std::move(st); break;
            }
            lambda *= 0.5;
        }
        if (!accepted) break;
        e = te; b = tb; cur = std::move(trial);
        wp = cur.p; wc = cur.cav;
    }
    eq.eps = e; eq.beta = b; eq.sol = cur;
    auto [r1, r2] = resOf(cur);
    eq.residual_rel = std::hypot(r1, r2) / cond.W;
    eq.converged = eq.residual_rel <= rootTol;
    return eq;
}

// Cheap global starter: scan beta on the COARSE grid at a few eps levels,
// locate Ix=0 brackets, score full equilibrium residual (biased toward the
// physical downward-load attitude beta~pi), then run Newton on the TARGET grid.
Equilibrium globalStarter(const Config& cfg, const Condition& cond, double g,
                          int nt, int nz) {
    const int snt = cfg.coarse_ntheta, snz = cfg.coarse_nz;
    const int NB = 24;
    double bestScore = 1e300;
    double bestE = 0.5, bestB = 3.141592653589793;
    const double epsLevels[] = {0.3, 0.6, 0.85};
    for (double e0 : epsLevels) {
        std::vector<double> bv(NB + 1), ix(NB + 1), iy(NB + 1);
        for (int k = 0; k <= NB; ++k) {
            bv[k] = 2.0 * 3.141592653589793 * k / NB;
            PressureSolution s = solvePressure(cfg, g, e0, bv[k], cond.U, snt, snz,
                                                nullptr, nullptr, nullptr, 1e-7);
            ix[k] = s.Ix; iy[k] = s.Iy;
        }
        auto consider = [&](double bRoot, double ixRoot, double iyRoot) {
            double score = std::hypot(ixRoot, iyRoot + cond.W) / cond.W
                         + 0.02 * std::fabs(wrapPi(bRoot - 3.141592653589793));
            if (score < bestScore) { bestScore = score; bestE = e0; bestB = bRoot; }
        };
        for (int k = 0; k < NB; ++k) {
            consider(bv[k], ix[k], iy[k]);
            if (ix[k] * ix[k + 1] < 0.0) {
                double lo = bv[k], hi = bv[k + 1], flo = ix[k];
                for (int it = 0; it < 8; ++it) {
                    double mid = 0.5 * (lo + hi);
                    PressureSolution sm = solvePressure(cfg, g, e0, mid, cond.U, snt, snz,
                                                         nullptr, nullptr, nullptr, 1e-7);
                    if (flo * sm.Ix <= 0.0) hi = mid; else { lo = mid; flo = sm.Ix; }
                }
                double br = 0.5 * (lo + hi);
                PressureSolution sr = solvePressure(cfg, g, e0, br, cond.U, snt, snz,
                                                     nullptr, nullptr, nullptr, 1e-7);
                consider(br, sr.Ix, sr.Iy);
            }
        }
    }
    Equilibrium eq = runNewton(cfg, cond, g, nt, nz, bestE, bestB,
                               cfg.root_tol, cfg.root_maxiter,
                               nullptr, nullptr, 1e-9);
    if (eq.converged) return eq;
    return runNewton(cfg, cond, g, nt, nz, bestE, bestB, 1e-7, cfg.root_maxiter * 2,
                     nullptr, nullptr, 1e-8);
}

} // namespace

int availableCpus() {
    if (FILE* f = std::fopen("/sys/fs/cgroup/cpu.max", "r")) {
        char buf[128] = {0};
        if (std::fgets(buf, sizeof(buf), f)) {
            long quota = 0, period = 0;
            if (std::sscanf(buf, "%ld %ld", &quota, &period) == 2 && quota > 0 && period > 0) {
                std::fclose(f);
                return std::max(1, (int)((quota + period - 1) / period));
            }
        }
        std::fclose(f);
    }
    if (FILE* f = std::fopen("/sys/fs/cgroup/cpu/cpu.cfs_quota_us", "r")) {
        long quota = -1;
        if (std::fscanf(f, "%ld", &quota) == 1 && quota > 0) {
            std::fclose(f);
            long period = 100000;
            if (FILE* fp = std::fopen("/sys/fs/cgroup/cpu/cpu.cfs_period_us", "r")) {
                std::fscanf(fp, "%ld", &period);
                std::fclose(fp);
            }
            return std::max(1, (int)((quota + period - 1) / period));
        }
        std::fclose(f);
    }
    unsigned h = std::thread::hardware_concurrency();
    return h ? (int)h : 1;
}

Equilibrium equilibrate(const Config& cfg, const Condition& cond,
                        double theta_g_rad, double eps_cap,
                        int ntheta, int nz,
                        double eps_guess, double beta_guess,
                        double tolOverride, int maxIterOverride, bool allowGlobal,
                        double cgTolOverride) {
    double tol = tolOverride > 0.0 ? tolOverride : cfg.root_tol;
    int maxIt = maxIterOverride > 0 ? maxIterOverride : cfg.root_maxiter;
    Equilibrium eq;
    eq.eps_cap = eps_cap;
    bool hasGuess = std::isfinite(eps_guess) && std::isfinite(beta_guess)
                    && eps_guess > 0.0 && eps_guess < 0.999999;
    if (hasGuess) {
        eq = runNewton(cfg, cond, theta_g_rad, ntheta, nz,
                       eps_guess, beta_guess, tol, maxIt,
                       nullptr, nullptr, cgTolOverride);
        eq.eps_cap = eps_cap;
        if (eq.converged) {
            eq.feasible = eq.eps <= eps_cap + 1e-7;
            return eq;
        }
        if (!allowGlobal) return eq; // bounded hot path: return best effort
    }
    eq = globalStarter(cfg, cond, theta_g_rad, ntheta, nz);
    eq.eps_cap = eps_cap;
    if (eq.converged) eq.feasible = eq.eps <= eps_cap + 1e-7;
    return eq;
}

// ---------------------------------------------------------------------------
// Arc helpers
// ---------------------------------------------------------------------------
bool angleInArcs(double angDeg, const std::vector<std::pair<double,double>>& arcs,
                 double tolDeg) {
    double a = std::fmod(angDeg, 360.0); if (a < 0) a += 360.0;
    for (auto [s, L] : arcs) {
        double e = s + L;
        if (e <= 360.0 + 1e-12) {
            if (a >= s - tolDeg && a <= e + tolDeg) return true;
        } else {
            if (a >= s - tolDeg || a <= e - 360.0 + tolDeg) return true;
        }
    }
    return false;
}

std::vector<std::pair<double,double>> intersectArcs(
        const std::vector<std::vector<std::pair<double,double>>>& all) {
    if (all.empty()) return {};
    // Flatten every circular arc into linear intervals inside [0,360].
    std::vector<std::pair<double,double>> cur{{0.0, 360.0}};
    for (const auto& arcs : all) {
        std::vector<std::pair<double,double>> iv;
        for (auto [s, L] : arcs) {
            double e = s + L;
            if (e <= 360.0 + 1e-12) iv.push_back({s, std::min(360.0, e)});
            else { iv.push_back({s, 360.0}); iv.push_back({0.0, e - 360.0}); }
        }
        std::sort(iv.begin(), iv.end());
        std::vector<std::pair<double,double>> nxt;
        for (auto [a0, a1] : cur) {
            for (auto [b0, b1] : iv) {
                double lo = std::max(a0, b0), hi = std::min(a1, b1);
                if (hi - lo > 1e-9) nxt.push_back({lo, hi});
            }
        }
        std::sort(nxt.begin(), nxt.end());
        std::vector<std::pair<double,double>> merged;
        for (auto [lo, hi] : nxt) {
            if (!merged.empty() && lo <= merged.back().second + 1e-9)
                merged.back().second = std::max(merged.back().second, hi);
            else merged.push_back({lo, hi});
        }
        cur = std::move(merged);
        if (cur.empty()) break;
    }
    return cur;
}

// ---------------------------------------------------------------------------
// Per-condition sweep + refined crossing discovery.
// ---------------------------------------------------------------------------
namespace {

struct TrackPoint { double g, eps, betaDeg, res; bool conv; };

// Persistent continuation state for the coarse theta_g sweep: keeps the warm
// pressure/cavitation field across neighbouring groove angles and carries an
// approximate 2x2 Jacobian so most sweep points need only a base residual plus
// one damped step (~2 Reynolds solves instead of a full Newton).
struct ScanTracker {
    std::vector<double> warmP;
    std::vector<unsigned char> warmCav;
    double eps = 0.6;
    double beta = 3.141592653589793;
    double J[4] = {0, 0, 0, 0}; // J = [[dIx/deps, dIx/dbeta],[dIy/deps, dIy/dbeta]]
    bool haveJ = false;
    int sinceJ = 0;

    PressureSolution evalAt(const Config& cfg, const Condition& c, double gRad,
                            int nt, int nz, double e, double b, double cgTol) {
        PressureSolution s = solvePressure(cfg, gRad, e, b, c.U, nt, nz,
                                            warmP.empty() ? nullptr : warmP.data(),
                                            warmCav.empty() ? nullptr : warmCav.data(),
                                            nullptr, cgTol);
        warmP = s.p;
        warmCav = s.cav;
        return s;
    }
};

// Cheap but robust seed at theta_g=0: coarse beta scan at two eps levels,
// pick the best full residual sample, then a short seeded Newton.
Equilibrium cheapSeed(const Config& cfg, const Condition& c, double gDeg,
                      double epsCap, int nt, int nz) {
    const double PI = 3.14159265358979323846;
    double g = degToRad(gDeg);
    double bestScore = 1e300, bestE = 0.6, bestB = PI;
    const double epsLevels[] = {0.45, 0.75};
    const int NB = 16;
    for (double e0 : epsLevels) {
        for (int k = 0; k < NB; ++k) {
            double b = 2.0 * PI * k / NB;
            PressureSolution s = solvePressure(cfg, g, e0, b, c.U,
                                                cfg.coarse_ntheta, cfg.coarse_nz,
                                                nullptr, nullptr, nullptr, 1e-7);
            double score = std::hypot(s.Ix, s.Iy + c.W) / c.W
                         + 0.02 * std::fabs(wrapPi(b - PI));
            if (score < bestScore) { bestScore = score; bestE = e0; bestB = b; }
        }
    }
    Equilibrium eq = equilibrate(cfg, c, g, epsCap, nt, nz, bestE, bestB,
                                 1e-7, 12, /*allowGlobal=*/false, 1e-8);
    if (eq.converged) return eq;
    return equilibrate(cfg, c, g, epsCap, nt, nz, bestE, bestB,
                       1e-5, 20, /*allowGlobal=*/false, 1e-7);
}

// One continuation step at a sweep angle; fills tp and updates st.
// The previous angle's solution is the predictor; we take at most a few
// damped Newton corrections (first may reuse the carried Jacobian) so the
// coarse track stays at the scan tolerance and its epsilon is trustworthy.
void scanStep(const Config& cfg, const Condition& c, double gDeg,
              double epsCap, int nt, int nz, ScanTracker& st, TrackPoint& tp, bool dbg,
              double tolOverride = -1.0) {
    double g = degToRad(gDeg);
    double tol = tolOverride > 0.0 ? tolOverride : cfg.scan_root_tol;

    PressureSolution cur = st.evalAt(cfg, c, g, nt, nz, st.eps, st.beta, 1e-7);
    double r1 = cur.Ix, r2 = cur.Iy + c.W;
    double rn = std::hypot(r1, r2);
    double rel = rn / c.W;
    double e = st.eps, b = st.beta;
    tp.g = gDeg; tp.eps = e; tp.betaDeg = radToDeg(b); tp.res = rel; tp.conv = rel <= tol;
    if (tp.conv) return;

    for (int corr = 0; corr < 3; ++corr) {
        double j11, j12, j21, j22;
        bool useCarried = (corr == 0 && st.haveJ);
        if (useCarried) {
            j11 = st.J[0]; j12 = st.J[1]; j21 = st.J[2]; j22 = st.J[3];
        } else {
            double he = 1e-4, hb = 1e-4;
            PressureSolution sp = st.evalAt(cfg, c, g, nt, nz, e + he, b, 1e-7);
            PressureSolution sb = st.evalAt(cfg, c, g, nt, nz, e, b + hb, 1e-7);
            j11 = (sp.Ix - cur.Ix) / he;
            j21 = (sp.Iy - cur.Iy) / he;
            j12 = (sb.Ix - cur.Ix) / hb;
            j22 = (sb.Iy - cur.Iy) / hb;
            st.J[0] = j11; st.J[1] = j12; st.J[2] = j21; st.J[3] = j22;
            st.haveJ = true; st.sinceJ = 0;
        }
        double det = j11 * j22 - j12 * j21;
        double de = 0.0, db = 0.0;
        if (std::isfinite(det) && std::fabs(det) > 1e-14) {
            de = -(j22 * r1 - j12 * r2) / det;
            db = -(-j21 * r1 + j11 * r2) / det;
            if (std::fabs(de) > 0.25) de = std::copysign(0.25, de);
            if (std::fabs(db) > 0.6) db = std::copysign(0.6, db);
        }

        double lambda = 1.0;
        bool accepted = false;
        double te = e, tb = b;
        PressureSolution trial;
        for (int ls = 0; ls < 6; ++ls) {
            te = e + lambda * de;
            tb = b + lambda * db;
            if (te < 1e-4 || te > 0.995) { lambda *= 0.5; continue; }
            PressureSolution tr = st.evalAt(cfg, c, g, nt, nz, te, tb, 1e-7);
            double rn2 = std::hypot(tr.Ix, tr.Iy + c.W);
            if (rn2 < rn * (1.0 - 1e-3) || rn2 / c.W <= tol) {
                accepted = true; trial = std::move(tr); break;
            }
            lambda *= 0.5;
        }
        if (!accepted) break;

        e = te; b = tb; cur = std::move(trial);
        r1 = cur.Ix; r2 = cur.Iy + c.W; rn = std::hypot(r1, r2);
        st.eps = e; st.beta = b;
        st.warmP = cur.p; st.warmCav = cur.cav;
        double nr = rn / c.W;
        tp.eps = e; tp.betaDeg = radToDeg(b); tp.res = nr; tp.conv = nr <= tol;
        if (tp.conv) return;
    }

    if (!tp.conv) {
        // Rare: quasi corrections stalled; bounded exact seeded Newton.
        Equilibrium eq = equilibrate(cfg, c, g, epsCap, nt, nz,
                                      st.eps, st.beta, 1e-6, 6, false, 1e-7);
        st.eps = eq.eps; st.beta = eq.beta;
        if (!eq.sol.p.empty()) { st.warmP = eq.sol.p; st.warmCav = eq.sol.cav; }
        st.haveJ = false;
        tp.eps = eq.eps; tp.betaDeg = radToDeg(eq.beta);
        tp.res = eq.residual_rel; tp.conv = eq.converged;
        if (dbg) std::fprintf(stderr, "[scan step] fallback Newton g=%.1f conv=%d res=%.2e\n",
                              gDeg, (int)eq.converged, eq.residual_rel);
    }
}

// Fast fine-grid margin for bisection / arc decisions: seeded from the coarse
// track, one damped Newton correction, and a persistent warm pressure/cavity
// state shared across probes (avoids a cold active-set solve per evaluation).
double fineMarginWarm(ScanTracker& fst, const Config& cfg, const Condition& c,
                      double gDeg, double epsCap,
                      const std::vector<TrackPoint>& track) {
    double step = track.size() > 1 ? track[1].g - track[0].g : 1.0;
    int k = (int)std::lround(gDeg / step);
    k = ((k % (int)track.size()) + (int)track.size()) % (int)track.size();
    double e = track[k].eps;
    double b = degToRad(track[k].betaDeg);
    double g = degToRad(gDeg);
    PressureSolution cur = fst.evalAt(cfg, c, g, cfg.fine_ntheta, cfg.fine_nz, e, b, 1e-7);
    double r1 = cur.Ix, r2 = cur.Iy + c.W;
    double rn = std::hypot(r1, r2);
    if (rn / c.W <= 2e-5) return e - epsCap;

    double he = 1e-4, hb = 1e-4;
    PressureSolution sp = fst.evalAt(cfg, c, g, cfg.fine_ntheta, cfg.fine_nz, e + he, b, 1e-7);
    PressureSolution sb = fst.evalAt(cfg, c, g, cfg.fine_ntheta, cfg.fine_nz, e, b + hb, 1e-7);
    double j11 = (sp.Ix - cur.Ix) / he;
    double j21 = (sp.Iy - cur.Iy) / he;
    double j12 = (sb.Ix - cur.Ix) / hb;
    double j22 = (sb.Iy - cur.Iy) / hb;
    double det = j11 * j22 - j12 * j21;
    double de = 0.0, db = 0.0;
    if (std::isfinite(det) && std::fabs(det) > 1e-14) {
        de = -(j22 * r1 - j12 * r2) / det;
        db = -(-j21 * r1 + j11 * r2) / det;
        if (std::fabs(de) > 0.25) de = std::copysign(0.25, de);
        if (std::fabs(db) > 0.6) db = std::copysign(0.6, db);
    }
    double lambda = 1.0;
    for (int ls = 0; ls < 5; ++ls) {
        double te = e + lambda * de, tb = b + lambda * db;
        if (te > 1e-4 && te < 0.995) {
            PressureSolution tr = fst.evalAt(cfg, c, g, cfg.fine_ntheta, cfg.fine_nz, te, tb, 1e-7);
            double rn2 = std::hypot(tr.Ix, tr.Iy + c.W);
            if (rn2 < rn * (1.0 - 1e-3) || rn2 / c.W <= 1e-5) { e = te; break; }
        }
        lambda *= 0.5;
    }
    return e - epsCap;
}

ConditionResult analyzeCondition(const Config& cfg, const Condition& c,
                                 double epsCap) {
    ConditionResult CR;
    CR.index = -1; CR.W = c.W; CR.U = c.U;
    auto t0 = clk::now();
    int cnt = (int)std::lround(360.0 / cfg.scan_step_deg);
    cnt = std::max(36, cnt);
    double stepDeg = 360.0 / cnt;
    int cntCoarse = cfg.coarse_ntheta, cnz = cfg.coarse_nz;

    std::vector<TrackPoint> track(cnt);
    bool dbg = std::getenv("BEARING_DEBUG") != nullptr;
    auto tSweep = clk::now();
    ScanTracker st;
    // Cheap robust seed at theta_g = 0 (coarse beta scan + short Newton).
    Equilibrium seed = cheapSeed(cfg, c, 0.0, epsCap, cntCoarse, cnz);
    st.eps = (seed.eps > 1e-4 && seed.eps < 0.999999) ? seed.eps : 0.6;
    st.beta = seed.converged ? seed.beta : 3.141592653589793;
    if (seed.converged && !seed.sol.p.empty()) {
        st.warmP = seed.sol.p;
        st.warmCav = seed.sol.cav;
    }
    if (dbg) std::fprintf(stderr,
        "[scan cond W=%g U=%g] seed eps=%.4f beta=%.1f conv=%d res=%.2e %.0fms\n",
        c.W, c.U, st.eps, radToDeg(st.beta), (int)seed.converged,
        seed.residual_rel, msSince(tSweep));
    for (int k = 0; k < cnt; ++k) {
        double g = k * stepDeg;
        TrackPoint tp;
        scanStep(cfg, c, g, epsCap, cntCoarse, cnz, st, tp, dbg);
        track[k] = tp;
        if (dbg && (k % 60 == 0 || k == cnt - 1))
            std::fprintf(stderr,
                "[scan cond W=%g U=%g] k=%d/%d g=%.1f eps=%.4f beta=%.1f res=%.2e conv=%d %.0fms\n",
                c.W, c.U, k, cnt, g, tp.eps, tp.betaDeg, tp.res,
                (int)tp.conv, msSince(tSweep));
    }

    // ---- Fine-grid localization of eps*(theta_g) = eps_cap crossings ----
    const double band = 0.02; // coarse/fine epsilon ambiguity band
    std::vector<double> m(cnt);
    for (int k = 0; k < cnt; ++k) m[k] = track[k].eps - epsCap;

    std::vector<unsigned char> mark(cnt, 0);
    for (int k = 0; k < cnt; ++k) {
        int k2 = (k + 1) % cnt;
        if (std::fabs(m[k]) < band || track[k].res > 1e-3) mark[k] = 1;
        if (m[k] * m[k2] < 0.0) { mark[k] = 1; mark[k2] = 1; }
    }
    int nMark = 0;
    for (unsigned char x : mark) nMark += (int)x;

    struct Win { double lo, hi; };
    std::vector<Win> wins;
    bool coarseDecisive = false;
    if (nMark == 0) {
        bool allFeas = true, allInfeas = true;
        for (double mm : m) { if (mm > 1e-9) allFeas = false; if (mm < -1e-9) allInfeas = false; }
        if (allFeas) { CR.arcs.push_back({0.0, 360.0}); coarseDecisive = true; }
        else if (allInfeas) { coarseDecisive = true; } // CR.arcs stays empty
        else wins.push_back({0.0, 360.0});
    } else if (nMark == cnt) {
        wins.push_back({0.0, 360.0});
    } else {
        std::vector<std::pair<int,int>> runs;
        int k = 0;
        while (k < cnt) {
            if (!mark[k]) { ++k; continue; }
            int i0 = k;
            while (k < cnt && mark[k]) ++k;
            runs.push_back({i0, k - 1});
        }
        for (auto [i0, i1] : runs)
            wins.push_back({track[i0].g - 0.5 * stepDeg,
                            track[i1].g + 0.5 * stepDeg});
        // Merge a run straddling theta=0 into one lifted wrap window.
        if (runs.size() >= 2 && runs.front().first == 0 && runs.back().second == cnt - 1) {
            double lo = track[runs.back().first].g - 0.5 * stepDeg;
            double hi = 360.0 + track[runs.front().second].g + 0.5 * stepDeg;
            wins.erase(wins.begin());
            wins.pop_back();
            wins.insert(wins.begin(), {lo, hi});
        }
    }

    std::vector<double> crossings; // refined crossing angles in [0,360)
    ScanTracker fineCache;          // warm fine-grid state shared by probes
    auto bisectMargin = [&](double loLift, double hiLift, double flo) {
        double lo = loLift, hi = hiLift;
        for (int it = 0; it < cfg.endpoint_maxiter; ++it) {
            double mid = 0.5 * (lo + hi);
            double midNorm = std::fmod(mid, 360.0);
            if (midNorm < 0) midNorm += 360.0;
            double fm = fineMarginWarm(fineCache, cfg, c, midNorm, epsCap, track);
            if (!std::isfinite(fm)) break;
            if (dbg && it < 8)
                std::fprintf(stderr, "[bisect] mid=%.3f fm=%.5f w=%.4f\n", midNorm, fm, hi - lo);
            if (std::fabs(hi - lo) <= cfg.endpoint_tol_deg) {
                crossings.push_back(midNorm);
                if (dbg) std::fprintf(stderr, "[bisect] -> %.3f (w=%.4f)\n", midNorm, hi - lo);
                return;
            }
            if (flo * fm <= 0.0) hi = mid;
            else { lo = mid; flo = fm; }
        }
        double mid = 0.5 * (lo + hi);
        double midNorm = std::fmod(mid, 360.0); if (midNorm < 0) midNorm += 360.0;
        crossings.push_back(midNorm);
    };

    // Fine-grid continuation screening inside each candidate window; only
    // sign-changing screen brackets are refined by bisection.
    for (const Win& w : wins) {
        double width = w.hi - w.lo;
        double ss = width > 120.0 ? 5.0 : (width > 30.0 ? 3.0 : 1.5);
        int J = std::max(2, (int)std::ceil(width / ss));
        ss = width / J;
        double loNorm = std::fmod(w.lo, 360.0); if (loNorm < 0) loNorm += 360.0;
        int kseed = (int)std::lround(loNorm / stepDeg) % cnt;
        ScanTracker fst;
        fst.eps = track[kseed].eps;
        fst.beta = degToRad(track[kseed].betaDeg);
        std::vector<double> fg(J + 1);
        for (int j = 0; j <= J; ++j) {
            double q = w.lo + j * ss;
            double qNorm = std::fmod(q, 360.0); if (qNorm < 0) qNorm += 360.0;
            TrackPoint tp;
            scanStep(cfg, c, qNorm, epsCap, cfg.screen_ntheta, cfg.screen_nz,
                     fst, tp, dbg, 1e-5);
            fg[j] = tp.eps - epsCap;
        }
        if (dbg) std::fprintf(stderr, "[window] [%.2f,%.2f] grid=%dx%d J=%d ss=%.2f fg0=%.4f fgN=%.4f\n",
                               w.lo, w.hi, cfg.screen_ntheta, cfg.screen_nz, J, ss,
                               fg.front(), fg.back());
        for (int j = 0; j < J; ++j) {
            if (std::isfinite(fg[j]) && std::isfinite(fg[j + 1]) && fg[j] * fg[j + 1] < 0.0)
                bisectMargin(w.lo + j * ss, w.lo + (j + 1) * ss, fg[j]);
        }
    }

    // Deduplicate / sort refined crossings.
    std::sort(crossings.begin(), crossings.end());
    std::vector<double> bounds;
    for (double ang : crossings) {
        if (bounds.empty() || std::fabs(ang - bounds.back()) > 0.15) bounds.push_back(ang);
    }
    if (bounds.size() >= 2 && bounds.front() < 0.15 && bounds.back() > 359.85)
        bounds.pop_back();
    if (dbg) {
        std::string bs;
        for (double bv : bounds) { char buf[32]; std::snprintf(buf, sizeof(buf), "%.3f ", bv); bs += buf; }
        std::fprintf(stderr, "[bounds] n=%zu: %s\n", bounds.size(), bs.c_str());
    }

    // Build arcs from bounds by testing interval midpoints on the fine grid.
    auto arcsFromBounds = [&](const std::vector<double>& bd) {
        CR.arcs.clear();
        int nb = (int)bd.size();
        for (int kk = 0; kk < nb; ++kk) {
            double a = bd[kk], b = bd[(kk + 1) % nb], mid;
            if (kk + 1 < nb) mid = 0.5 * (a + b);
            else mid = (a + (b + 360.0)) * 0.5;
            if (mid >= 360.0) mid -= 360.0;
            double fm = fineMarginWarm(fineCache, cfg, c, mid, epsCap, track);
            bool feasible = fm <= 1e-4;
            if (dbg) std::fprintf(stderr, "[arc] mid=%.2f fm=%.5f feasible=%d\n",
                                  mid, fm, (int)feasible);
            if (feasible) {
                if (kk + 1 < nb) CR.arcs.push_back({a, b - a});
                else CR.arcs.push_back({a, (360.0 - a) + b});
            }
        }
    };

    if (coarseDecisive) {
        // arcs already set (full or empty) from the decisive coarse curve.
    } else if (!bounds.empty()) {
        arcsFromBounds(bounds);
    } else {
        // No refined crossing: probe the coarse extremal angles + quadrants on
        // the fine grid to decide full-feasible vs empty; if signs straddle,
        // run a full fine screening at 2 deg and localise its brackets.
        std::vector<double> probes;
        int kMax = 0, kMin = 0;
        for (int k = 1; k < cnt; ++k) {
            if (m[k] > m[kMax]) kMax = k;
            if (m[k] < m[kMin]) kMin = k;
        }
        probes.push_back(track[kMax].g); probes.push_back(track[kMin].g);
        for (double q : {0.0, 180.0}) probes.push_back(q);
        std::vector<double> pf;
        for (double p : probes) {
            double fm = fineMarginWarm(fineCache, cfg, c, p, epsCap, track);
            pf.push_back(fm);
        }
        bool pos = false, neg = false;
        for (double fm : pf) { if (fm > 1e-4) pos = true; if (fm < -1e-4) neg = true; }
        if (!pos) CR.arcs.push_back({0.0, 360.0});
        else if (!neg) CR.arcs.clear();
        else {
            if (dbg) std::fprintf(stderr, "[localize] probe straddle; full screen scan\n");
            ScanTracker fst;
            fst.eps = track[0].eps; fst.beta = degToRad(track[0].betaDeg);
            const int J = 90; double ss = 4.0;
            std::vector<double> fg(J + 1);
            for (int j = 0; j <= J; ++j) {
                double q = j * ss;
                TrackPoint tp;
                scanStep(cfg, c, q, epsCap, cfg.screen_ntheta, cfg.screen_nz, fst, tp, dbg, 1e-5);
                fg[j] = tp.eps - epsCap;
            }
            std::vector<double> bx;
            for (int j = 0; j < J; ++j)
                if (std::isfinite(fg[j]) && std::isfinite(fg[j + 1]) && fg[j] * fg[j + 1] < 0.0) {
                    crossings.clear();
                    bisectMargin(j * ss, (j + 1) * ss, fg[j]);
                    bx.insert(bx.end(), crossings.begin(), crossings.end());
                    crossings.clear();
                }
            std::sort(bx.begin(), bx.end());
            std::vector<double> bb;
            for (double ang : bx)
                if (bb.empty() || std::fabs(ang - bb.back()) > 0.15) bb.push_back(ang);
            if (bb.size() >= 2 && bb.front() < 0.15 && bb.back() > 359.85) bb.pop_back();
            if (bb.empty()) CR.arcs.push_back({0.0, 360.0});
            else arcsFromBounds(bb);
        }
    }
    CR.elapsed_ms = msSince(t0);
    // Expose coarse track for branch-consistent inspection seeding.
    CR.track.reserve(track.size());
    for (auto& tp : track) CR.track.push_back({tp.g, tp.eps, tp.betaDeg, tp.res, tp.conv});
    CR.eq.eps_cap = epsCap;
    return CR;
}

} // namespace

Analysis runAnalysis(const Config& cfg, const std::vector<Condition>& conds,
                     double h_min) {
    Analysis A;
    A.h_min = h_min;
    if (conds.empty() || conds.size() > 6) { A.error = "conditions must be 1..6"; return A; }
    for (auto& c : conds) if (!(c.W > 0) || !(c.U > 0)) { A.error = "W and U must be positive"; return A; }
    if (!(h_min > 0)) { A.error = "h_min must be positive"; return A; }

    double epsCap = std::min(cfg.eps_hard_max, 1.0 - h_min);
    A.eps_cap = epsCap;
    if (epsCap <= 1e-6) {
        A.ok = true;
        A.conditions.resize(conds.size());
        for (size_t i = 0; i < conds.size(); ++i) {
            A.conditions[i].index = (int)i; A.conditions[i].W = conds[i].W; A.conditions[i].U = conds[i].U;
            A.conditions[i].note = "h_min too high: no positive eccentricity is allowed";
        }
        A.elapsed_ms = 0;
        return A;
    }

    auto t0 = clk::now();
    int cpuAvail = availableCpus();
    int nth = cfg.threads > 0 ? std::min(cfg.threads, (int)conds.size())
                               : std::min((int)conds.size(), cpuAvail);
    A.threads_used = nth;

    A.conditions.resize(conds.size());
    parallelFor((int)conds.size(), nth, [&](int i) {
        try {
            ConditionResult CR = analyzeCondition(cfg, conds[i], epsCap);
            CR.index = i;
            A.conditions[i] = std::move(CR);
        } catch (const std::exception& ex) {
            A.conditions[i].index = i;
            A.conditions[i].W = conds[i].W;
            A.conditions[i].U = conds[i].U;
            A.conditions[i].note = std::string("solver error: ") + ex.what();
        }
    });

    std::vector<std::vector<std::pair<double,double>>> allArcs;
    for (auto& cr : A.conditions) allArcs.push_back(cr.arcs);
    auto linear = intersectArcs(allArcs);
    // Merge linear intervals touching both ends into one wrap segment.
    std::vector<Segment> segs;
    double wrapStart = -1, wrapEnd = -1;
    std::vector<std::pair<double,double>> middle;
    bool fullCircle = false;
    for (auto [lo, hi] : linear) {
        if (lo <= 1e-9 && hi >= 360.0 - 1e-9) { fullCircle = true; continue; }
        if (lo <= 1e-9) wrapStart = hi;          // interval [0, hi]
        if (hi >= 360.0 - 1e-9) wrapEnd = lo;    // interval [lo, 360]
        if (lo > 1e-9 && hi < 360.0 - 1e-9) middle.push_back({lo, hi});
    }
    if (fullCircle) {
        segs.push_back({0.0, 360.0});
    } else {
        if (wrapEnd >= 0 && wrapStart >= 0) {
            segs.push_back({wrapEnd, std::min(360.0, (360.0 - wrapEnd) + wrapStart)});
        }
        for (auto [lo, hi] : middle) segs.push_back({lo, hi - lo});
    }
    std::sort(segs.begin(), segs.end(), [](auto& x, auto& y){ return x.start_deg < y.start_deg; });
    A.segments = std::move(segs);
    A.elapsed_ms = msSince(t0);
    A.ok = true;
    return A;
}

// ---------------------------------------------------------------------------
// Inspection at a single theta_g.
// ---------------------------------------------------------------------------
InspectResult runInspect(const Config& cfg, const std::vector<Condition>& conds,
                         double h_min, double theta_g_deg,
                         bool want_field, int field_ntheta, int field_nz,
                         int field_condition,
                         const std::vector<double>* seed_eps,
                         const std::vector<double>* seed_beta_rad) {
    InspectResult R;
    R.theta_g_deg = theta_g_deg;
    if (conds.empty() || conds.size() > 6) { R.error = "conditions must be 1..6"; return R; }
    for (auto& c : conds) if (!(c.W > 0) || !(c.U > 0)) { R.error = "W and U must be positive"; return R; }
    if (!(h_min > 0)) { R.error = "h_min must be positive"; return R; }
    double epsCap = std::min(cfg.eps_hard_max, 1.0 - h_min);
    auto t0 = clk::now();

    int workers = cfg.threads > 0 ? std::min(cfg.threads, (int)conds.size())
                                  : std::min((int)conds.size(), availableCpus());
    R.conditions.resize(conds.size());
    parallelFor((int)conds.size(), workers, [&](int i) {
        const Condition& c = conds[i];
        double se = (seed_eps && i < (int)seed_eps->size()) ? (*seed_eps)[i] : std::nan("");
        double sb = (seed_beta_rad && i < (int)seed_beta_rad->size()) ? (*seed_beta_rad)[i] : std::nan("");
        try {
            ConditionResult CR;
            CR.index = i; CR.W = c.W; CR.U = c.U;
            auto t1 = clk::now();
            CR.eq = equilibrate(cfg, c, degToRad(theta_g_deg), epsCap,
                                cfg.fine_ntheta, cfg.fine_nz, se, sb);
            CR.eq.eps_cap = epsCap;
            CR.elapsed_ms = msSince(t1);
            if (CR.eq.converged)
                CR.eq.feasible = CR.eq.eps <= epsCap + 1e-7;
            R.conditions[i] = std::move(CR);
        } catch (const std::exception& ex) {
            R.conditions[i].index = i;
            R.conditions[i].W = c.W; R.conditions[i].U = c.U;
            R.conditions[i].note = std::string("solver error: ") + ex.what();
        }
    });
    R.elapsed_ms = msSince(t0);
    R.ok = true;
    (void)want_field; (void)field_ntheta; (void)field_nz; (void)field_condition;
    return R;
}

void subsampleField(const PressureSolution& S, int fnt, int fnz,
                    std::vector<double>& out_p,
                    std::vector<double>& out_theta_deg,
                    std::vector<double>& out_z,
                    std::vector<unsigned char>* out_cav) {
    fnt = std::max(8, fnt); fnz = std::max(5, fnz);
    out_p.assign(fnt * fnz, 0.0);
    out_theta_deg.resize(fnt);
    out_z.resize(fnz);
    if (out_cav) out_cav->assign(fnt * fnz, 0);
    for (int k = 0; k < fnt; ++k) out_theta_deg[k] = 360.0 * k / fnt;
    for (int l = 0; l < fnz; ++l) out_z[l] = -0.5 + (double)l / (fnz - 1);

    const double PI = 3.14159265358979323846;
    for (int k = 0; k < fnt; ++k) {
        double th = out_theta_deg[k] * PI / 180.0;
        double fi = th / S.dt;
        int i0 = (int)std::floor(fi);
        double ti = fi - i0;
        i0 = ((i0 % S.ntheta) + S.ntheta) % S.ntheta;
        int i1 = (i0 + 1) % S.ntheta;
        for (int l = 0; l < fnz; ++l) {
            double zz = out_z[l];
            double fj = (zz + 0.5) / S.dz;
            int j0 = (int)std::floor(fj);
            double tj = fj - j0;
            j0 = std::max(0, std::min(S.nz - 2, j0));
            int j1 = j0 + 1;
            double p00 = S.p[i0 * S.nz + j0];
            double p10 = S.p[i1 * S.nz + j0];
            double p01 = S.p[i0 * S.nz + j1];
            double p11 = S.p[i1 * S.nz + j1];
            double pxy0 = p00 * (1 - ti) + p10 * ti;
            double pxy1 = p01 * (1 - ti) + p11 * ti;
            out_p[k * fnz + l] = pxy0 * (1 - tj) + pxy1 * tj; // k(theta)*fnz+l(z)
            if (out_cav) {
                int ni = ti < 0.5 ? i0 : i1;
                int nj = tj < 0.5 ? j0 : j1;
                (*out_cav)[k * fnz + l] = S.cav[ni * S.nz + nj] ? 1 : 0;
            }
        }
    }
}

} // namespace bearing
