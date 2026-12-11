// C ABI / JSON entry point for the bearing solver library.
#include "bearing/bearing.h"
#include "bearing_core.hpp"
#include "json_min.hpp"

#include <cstdlib>
#include <cstring>
#include <exception>
#include <string>
#include <vector>

using namespace bearing;
using bjson::Value;

namespace {

Config parseConfig(const bjson::Value& req) {
    Config cfg;
    const bjson::Value* c = req.find("config");
    if (c && c->type == bjson::Type::Object) {
        cfg.fine_ntheta = (int)c->number("fine_ntheta", cfg.fine_ntheta);
        cfg.fine_nz = (int)c->number("fine_nz", cfg.fine_nz);
        cfg.coarse_ntheta = (int)c->number("coarse_ntheta", cfg.coarse_ntheta);
        cfg.coarse_nz = (int)c->number("coarse_nz", cfg.coarse_nz);
        cfg.screen_ntheta = (int)c->number("screen_ntheta", cfg.screen_ntheta);
        cfg.screen_nz = (int)c->number("screen_nz", cfg.screen_nz);
        cfg.cg_tol = c->number("cg_tol", cfg.cg_tol);
        cfg.cg_maxiter = (int)c->number("cg_maxiter", cfg.cg_maxiter);
        cfg.root_tol = c->number("root_tol", cfg.root_tol);
        cfg.root_maxiter = (int)c->number("root_maxiter", cfg.root_maxiter);
        cfg.scan_step_deg = c->number("scan_step_deg", cfg.scan_step_deg);
        cfg.endpoint_tol_deg = c->number("endpoint_tol_deg", cfg.endpoint_tol_deg);
        cfg.endpoint_maxiter = (int)c->number("endpoint_maxiter", cfg.endpoint_maxiter);
        cfg.threads = (int)c->number("threads", cfg.threads);
        cfg.groove_p = c->number("groove_p", cfg.groove_p);
        cfg.groove_half_angle = c->number("groove_half_angle", cfg.groove_half_angle);
        cfg.groove_half_z = c->number("groove_half_z", cfg.groove_half_z);
        cfg.eps_hard_max = c->number("eps_hard_max", cfg.eps_hard_max);
        cfg.max_cav_regions = (int)c->number("max_cav_regions", cfg.max_cav_regions);
    }
    // Sanity clamps.
    cfg.fine_ntheta = std::max(24, std::min(2000, cfg.fine_ntheta));
    cfg.fine_nz = std::max(9, std::min(401, cfg.fine_nz));
    cfg.coarse_ntheta = std::max(24, std::min(1000, cfg.coarse_ntheta));
    cfg.coarse_nz = std::max(9, std::min(201, cfg.coarse_nz));
    cfg.screen_ntheta = std::max(24, std::min(1000, cfg.screen_ntheta));
    cfg.screen_nz = std::max(9, std::min(201, cfg.screen_nz));
    cfg.scan_step_deg = std::max(0.05, std::min(10.0, cfg.scan_step_deg));
    cfg.endpoint_tol_deg = std::max(1e-4, std::min(1.0, cfg.endpoint_tol_deg));
    return cfg;
}

std::vector<Condition> parseConditions(const bjson::Value& req, bool& ok, std::string& err) {
    std::vector<Condition> conds;
    const bjson::Value* arr = req.find("conditions");
    if (!arr || arr->type != bjson::Type::Array || arr->arr.empty()) {
        // Single-condition shorthand.
        if (req.has("W") && req.has("U")) {
            Condition c{req.number("W", 0), req.number("U", 0)};
            if (!(c.W > 0) || !(c.U > 0)) { err = "W and U must be positive"; ok = false; return conds; }
            conds.push_back(c);
            ok = true;
            return conds;
        }
        err = "conditions must be a non-empty array of {W,U} (at most 6)";
        ok = false;
        return conds;
    }
    if (arr->arr.size() > 6) { err = "at most 6 conditions are allowed"; ok = false; return conds; }
    for (const auto& v : arr->arr) {
        if (v.type != bjson::Type::Object) { err = "each condition must be an object {W,U}"; ok = false; return conds; }
        Condition c{v.number("W", 0.0), v.number("U", 0.0)};
        if (!(c.W > 0) || !(c.U > 0)) { err = "W and U must be positive numbers"; ok = false; return conds; }
        conds.push_back(c);
    }
    ok = true;
    return conds;
}

Value arcsJson(const std::vector<std::pair<double,double>>& arcs) {
    Value a; a.type = bjson::Type::Array;
    for (auto [s, L] : arcs) {
        Value o; o.type = bjson::Type::Object;
        o.set("start_deg", Value(s));
        o.set("length_deg", Value(L));
        o.set("end_deg", Value(std::fmod(s + L, 360.0)));
        o.set("wraps", Value(s + L > 360.0 + 1e-9));
        a.push(o);
    }
    return a;
}

Value regionJson(const CavRegion& r) {
    Value o; o.type = bjson::Type::Object;
    o.set("start_deg", Value(r.start_deg));
    o.set("length_deg", Value(r.length_deg));
    o.set("end_deg", Value(std::fmod(r.start_deg + r.length_deg, 360.0)));
    o.set("z_lo", Value(r.z_lo));
    o.set("z_hi", Value(r.z_hi));
    o.set("area", Value(r.area));
    o.set("nodes", Value((long long)r.nodes));
    return o;
}

Value trackJson(const std::vector<TrackPoint>& tr) {
    Value a; a.type = bjson::Type::Array;
    for (const auto& t : tr) {
        Value o; o.type = bjson::Type::Object;
        o.set("g_deg", Value(t.g_deg));
        o.set("eps", Value(t.eps));
        o.set("beta_deg", Value(t.beta_deg));
        o.set("residual", Value(t.residual));
        o.set("converged", Value(t.converged));
        a.push(o);
    }
    return a;
}

Value conditionSummaryJson(const ConditionResult& cr, bool withTrack) {
    Value o; o.type = bjson::Type::Object;
    o.set("index", Value((long long)cr.index));
    o.set("W", Value(cr.W));
    o.set("U", Value(cr.U));
    const Equilibrium& e = cr.eq;
    o.set("epsilon", Value(e.eps));
    o.set("beta_rad", Value(e.beta));
    o.set("beta_deg", Value(radToDeg(e.beta)));
    o.set("residual_rel", Value(e.residual_rel));
    o.set("converged", Value(e.converged));
    o.set("feasible", Value(e.feasible));
    o.set("eps_cap", Value(e.eps_cap));
    o.set("newton_iters", Value((long long)e.newton_iters));
    o.set("pmax", Value(e.sol.pmax));
    o.set("pmin", Value(e.sol.pmin));
    o.set("Ix", Value(e.sol.Ix));
    o.set("Iy", Value(e.sol.Iy));
    o.set("Fx", Value(e.sol.Fx));
    o.set("Fy", Value(e.sol.Fy));
    o.set("cg_iters", Value((long long)e.sol.cg_iters));
    o.set("solve_ms", Value(e.sol.elapsed_ms));
    o.set("elapsed_ms", Value(cr.elapsed_ms));
    o.set("cavitation", [&] {
        Value a; a.type = bjson::Type::Array;
        for (const auto& r : e.sol.regions) a.push(regionJson(r));
        return a;
    }());
    o.set("cavitation_count", Value((long long)e.sol.regions.size()));
    o.set("arcs", arcsJson(cr.arcs));
    if (withTrack) o.set("track", trackJson(cr.track));
    if (!cr.note.empty()) o.set("note", Value(cr.note));
    return o;
}

Value gridFieldJson(const PressureSolution& s, int fnt, int fnz, bool subsample) {
    Value g; g.type = bjson::Type::Object;
    std::vector<double> p, th, z;
    std::vector<unsigned char> cav;
    if (subsample) {
        subsampleField(s, fnt, fnz, p, th, z, &cav);
    } else {
        fnt = s.ntheta; fnz = s.nz;
        p = s.p; th = s.theta; z = s.z;
        cav = s.cav;
        for (auto& a : th) a = radToDeg(a);
    }
    g.set("ntheta", Value((long long)fnt));
    g.set("nz", Value((long long)fnz));
    Value ta; ta.type = bjson::Type::Array;
    for (double v : th) ta.push(Value(v));
    Value za; za.type = bjson::Type::Array;
    for (double v : z) za.push(Value(v));
    Value pa; pa.type = bjson::Type::Array;
    for (double v : p) pa.push(Value(v));
    Value ca; ca.type = bjson::Type::Array;
    for (unsigned char v : cav) ca.push(Value((long long)v));
    g.set("theta_deg", ta);
    g.set("z", za);
    g.set("p", pa);
    g.set("cav", ca);
    return g;
}

std::vector<double> parseSeed(const bjson::Value& req, const char* key, bool eps) {
    std::vector<double> out;
    const bjson::Value* s = req.find(key);
    if (!s || s->type != bjson::Type::Array) return out;
    for (const auto& v : s->arr) {
        if (v.type == bjson::Type::Number)
            out.push_back(eps ? v.num : degToRad(v.num)); // beta key is in degrees
        else if (v.type == bjson::Type::Object)
            out.push_back(eps ? v.number("eps", std::nan(""))
                              : degToRad(v.number("beta_deg", std::nan(""))));
        else out.push_back(std::nan(""));
    }
    return out;
}

std::string handleRequest(const std::string& text) {
    Value req = bjson::parse(text);
    std::string mode = req.string("mode", "analyze");
    Config cfg = parseConfig(req);
    double hMin = req.number("h_min", 0.1);

    Value resp; resp.type = bjson::Type::Object;
    resp.set("ok", Value(true));
    resp.set("mode", Value(mode));
    resp.set("version", Value(bearing_version()));

    if (mode == "solve") {
        // Direct pressure solve at explicit (theta_g, eps, beta, U).
        double gDeg = req.number("theta_g_deg", 0.0);
        double eps = req.number("eps", 0.5);
        double betaDeg = req.number("beta_deg", 180.0);
        double U = req.number("U", 1.0);
        int nt = (int)cfg.fine_ntheta, nz = (int)cfg.fine_nz;
        PressureSolution s = solvePressure(cfg, degToRad(gDeg), eps, degToRad(betaDeg), U, nt, nz);
        if (!s.ok) { resp.set("ok", Value(false)); resp.set("error", Value("pressure solve failed")); }
        else {
            Value sum; sum.type = bjson::Type::Object;
            sum.set("pmax", Value(s.pmax)); sum.set("pmin", Value(s.pmin));
            sum.set("Ix", Value(s.Ix)); sum.set("Iy", Value(s.Iy));
            sum.set("Fx", Value(s.Fx)); sum.set("Fy", Value(s.Fy));
            sum.set("cg_iters", Value((long long)s.cg_iters));
            sum.set("outer_ms", Value(s.elapsed_ms));
            Value ra; ra.type = bjson::Type::Array;
            for (const auto& r : s.regions) ra.push(regionJson(r));
            sum.set("cavitation", ra);
            resp.set("summary", sum);
            bool full = req.boolean("want_full_field", true);
            int fnt = (int)req.number("field_ntheta", 180);
            int fnz = (int)req.number("field_nz", 41);
            // full -> solver grid (subsample=false); otherwise display grid.
            resp.set("field", gridFieldJson(s, fnt, fnz, !full));
        }
        return bjson::dumpJson(resp);
    }

    bool parseOk; std::string err;
    std::vector<Condition> conds = parseConditions(req, parseOk, err);
    if (!parseOk) {
        resp.set("ok", Value(false)); resp.set("error", Value(err));
        return bjson::dumpJson(resp);
    }
    if (!(hMin > 0.0)) {
        resp.set("ok", Value(false)); resp.set("error", Value("h_min must be positive"));
        return bjson::dumpJson(resp);
    }

    if (mode == "inspect") {
        double gDeg = req.number("theta_g_deg", 0.0);
        bool wantField = req.boolean("want_field", true);
        int fnt = (int)req.number("field_ntheta", 160);
        int fnz = (int)req.number("field_nz", 41);
        int fc = (int)req.number("field_condition", 0);
        auto seedEps = parseSeed(req, "seed_eps", true);
        auto seedBeta = parseSeed(req, "seed_beta_deg", false);
        // seed_beta_deg arrives in degrees; convert inside parseSeed already.
        InspectResult R = runInspect(cfg, conds, hMin, gDeg, wantField, fnt, fnz, fc,
                                     seedEps.empty() ? nullptr : &seedEps,
                                     seedBeta.empty() ? nullptr : &seedBeta);
        if (!R.ok) { resp.set("ok", Value(false)); resp.set("error", Value(R.error)); return bjson::dumpJson(resp); }
        resp.set("theta_g_deg", Value(gDeg));
        resp.set("elapsed_ms", Value(R.elapsed_ms));
        Value carr; carr.type = bjson::Type::Array;
        for (const auto& cr : R.conditions) carr.push(conditionSummaryJson(cr, false));
        resp.set("conditions", carr);
        if (wantField && fc >= 0 && fc < (int)R.conditions.size()) {
            resp.set("field", gridFieldJson(R.conditions[fc].eq.sol, fnt, fnz, true));
            resp.set("field_condition", Value((long long)fc));
        }
        return bjson::dumpJson(resp);
    }

    // mode == analyze
    Analysis A = runAnalysis(cfg, conds, hMin);
    if (!A.ok) { resp.set("ok", Value(false)); resp.set("error", Value(A.error)); return bjson::dumpJson(resp); }
    resp.set("elapsed_ms", Value(A.elapsed_ms));
    resp.set("eps_cap", Value(A.eps_cap));
    resp.set("h_min", Value(A.h_min));
    resp.set("threads_used", Value((long long)A.threads_used));
    Value segs; segs.type = bjson::Type::Array;
    for (const auto& s : A.segments) {
        Value o; o.type = bjson::Type::Object;
        o.set("start_deg", Value(s.start_deg));
        o.set("length_deg", Value(s.length_deg));
        o.set("end_deg", Value(std::fmod(s.start_deg + s.length_deg, 360.0)));
        o.set("wraps", Value(s.start_deg + s.length_deg > 360.0 + 1e-9));
        segs.push(o);
    }
    resp.set("segments", segs);
    Value carr; carr.type = bjson::Type::Array;
    for (const auto& cr : A.conditions) carr.push(conditionSummaryJson(cr, true));
    resp.set("conditions", carr);
    return bjson::dumpJson(resp);
}

} // namespace

extern "C" BEARING_API const char* bearing_version(void) {
    return "1.0.0";
}

extern "C" BEARING_API char* bearing_request_json(const char* request_json) {
    try {
        if (!request_json) {
            std::string e = "{\"ok\":false,\"error\":\"null request\"}";
            return strdup(e.c_str());
        }
        std::string out = handleRequest(std::string(request_json));
        return strdup(out.c_str());
    } catch (const std::exception& ex) {
        Value r; r.type = bjson::Type::Object;
        r.set("ok", Value(false));
        r.set("error", Value(std::string("exception: ") + ex.what()));
        std::string out = bjson::dumpJson(r);
        return strdup(out.c_str());
    } catch (...) {
        const char* e = "{\"ok\":false,\"error\":\"unknown exception\"}";
        return strdup(e);
    }
}

extern "C" BEARING_API void bearing_free_string(char* p) {
    std::free(p);
}
