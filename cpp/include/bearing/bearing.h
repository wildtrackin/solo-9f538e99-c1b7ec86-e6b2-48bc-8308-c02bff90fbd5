/*
 * bearing.h - Sliding-journal bearing groove-angle selection library.
 *
 * Solves the dimensionless steady Reynolds equation
 *
 *     d/dtheta (h^3 dp/dtheta) + d/dz (h^3 dp/dz) = 6 U dh/dtheta,
 *     h(theta) = 1 - eps * cos(theta - beta),
 *
 * on theta in [0, 2*pi), z in [-0.5, 0.5], with
 *   - p = 0 at z = +/-0.5,
 *   - p = 0.05 inside the supply groove: angular distance to theta_g <= 0.1
 *     (periodic) and |z| <= 0.3,
 *   - Swift-Stieber cavitation: p >= 0, rupture region p = 0 with continuous
 *     pressure gradient at its boundary (active-set / obstacle solution).
 *
 * Force convention (film force acting on the journal, upward positive):
 *     Fx = - integral p sin(theta) dtheta dz
 *     Fy = - integral p cos(theta) dtheta dz
 * and equilibrium with a vertically downward load W is Fx = 0, Fy = W.
 *
 * The primary ABI is a JSON-in / JSON-out entry point so the library can be
 * used from Python (ctypes), the bundled CLI, or any other language.
 *
 * Build: see cpp/CMakeLists.txt or scripts/build_cpp.sh.
 */
#ifndef BEARING_BEARING_H
#define BEARING_BEARING_H

#include <stddef.h>

#if defined(_WIN32)
#  if defined(BEARING_BUILD_SHARED)
#    define BEARING_API __declspec(dllexport)
#  else
#    define BEARING_API __declspec(dllimport)
#  endif
#else
#  define BEARING_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Semantic version of the solver library. */
BEARING_API const char* bearing_version(void);

/*
 * Run a request encoded as UTF-8 JSON.
 *
 * Request schema (all fields optional except where noted):
 * {
 *   "mode": "analyze" | "inspect" | "solve",   // default "analyze"
 *   "config": {
 *     "fine_ntheta": 480, "fine_nz": 81,       // production Reynolds grid
 *     "coarse_ntheta": 180, "coarse_nz": 31,    // scanning grid
 *     "screen_ntheta": 240, "screen_nz": 41,   // window screening grid
 *     "cg_tol": 1e-10, "cg_maxiter": 20000,
 *     "root_tol": 1e-9,                        // equilibrium residual (rel)
 *     "root_maxiter": 30,
 *     "scan_step_deg": 1.0,                     // coarse theta_g step
 *     "endpoint_tol_deg": 0.05,                 // bisection precision
 *     "threads": 0,                             // 0 = cgroup/hardware CPUs
 *     "groove_p": 0.05, "groove_half_angle": 0.1, "groove_half_z": 0.3,
 *     "eps_hard_max": 0.95
 *   },
 *   "conditions": [ {"W": 2.0, "U": 1.0}, ... ],   // 1..6
 *   "h_min": 0.1,                                  // minimum film thickness floor
 *   "theta_g_deg": 123.0,                          // inspect / solve only
 *   "want_field": true, "field_ntheta": 180, "field_nz": 41,
 *   "field_condition": 0                          // which condition field to return
 * }
 *
 * Returns a malloc'd, NUL-terminated JSON string. The caller must release it
 * with bearing_free_string(). The returned JSON always contains "ok"
 * (boolean); on failure "error" holds a human readable message.
 */
BEARING_API char* bearing_request_json(const char* request_json);

/* Free a string returned by bearing_request_json(). */
BEARING_API void bearing_free_string(char* p);

#ifdef __cplusplus
}
#endif

#endif /* BEARING_BEARING_H */
