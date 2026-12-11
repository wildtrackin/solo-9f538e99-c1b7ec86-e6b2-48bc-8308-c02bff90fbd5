// Core bearing solver engine (C++17), independent of the JSON ABI layer.
#ifndef BEARING_CORE_HPP
#define BEARING_CORE_HPP

#include <vector>
#include <string>
#include <cstdint>
#include <cmath>
#include <utility>

namespace bearing {

struct Config {
    // Production (detail / endpoint refinement) Reynolds grid.
    int fine_ntheta = 480;
    int fine_nz = 81;
    // Coarse grid used while sweeping theta_g to locate segment brackets.
    int coarse_ntheta = 180;
    int coarse_nz = 31;
    // Intermediate grid used for fine-window screening (bracket discovery).
    int screen_ntheta = 240;
    int screen_nz = 41;

    // CG (SPD active-set linear solve) controls.
    double cg_tol = 1e-10;
    int cg_maxiter = 20000;

    // Equilibrium root controls (relative force residual target).
    double root_tol = 1e-9;
    int root_maxiter = 30;
    // Looser, bounded Newton used while sweeping theta_g continuation.
    double scan_root_tol = 1e-6;
    int scan_root_maxiter = 4;

    // theta_g sweep and endpoint bisection.
    double scan_step_deg = 1.0;
    double endpoint_tol_deg = 0.05;
    int    endpoint_maxiter = 40;

    // Parallelism across operating conditions (0 => hardware concurrency).
    int threads = 0;

    // Problem constants from the task statement.
    double groove_p = 0.05;
    double groove_half_angle = 0.1; // radians
    double groove_half_z = 0.3;
    double eps_hard_max = 0.95;

    int max_cav_regions = 32;
};

struct Condition {
    double W = 1.0; // vertical downward load (positive)
    double U = 1.0; // rotational speed (positive)
};

struct CavRegion {
    double start_deg = 0.0;  // circular arc start
    double length_deg = 0.0; // arc length in (0,360]
    double z_lo = 0.0;
    double z_hi = 0.0;
    double area = 0.0;       // integrated theta*z area of component
    int nodes = 0;
};

struct PressureSolution {
    bool ok = false;
    int ntheta = 0, nz = 0;
    double theta_g = 0.0;
    double eps = 0.0, beta = 0.0, U = 0.0;
    double dt = 0.0, dz = 0.0;

    std::vector<double> theta; // ntheta
    std::vector<double> z;     // nz
    std::vector<double> p;     // ntheta*nz, index i*nz+j
    std::vector<unsigned char> cav; // ntheta*nz, 1 = rupture node (p==0)

    // Raw radial integrals Ix = int p sinθ, Iy = int p cosθ.
    double Ix = 0.0, Iy = 0.0;
    // Film force on the journal: F = -I (upward is +y).
    double Fx = 0.0, Fy = 0.0;

    double pmax = 0.0;
    double pmin = 0.0;
    int cg_iters = 0;
    int outer_iters = 0;
    double elapsed_ms = 0.0;

    std::vector<CavRegion> regions;
};

struct Equilibrium {
    bool converged = false;      // root residual <= root_tol
    bool feasible = false;      // converged AND eps <= eps_cap (+small slack)
    double eps = 0.0;
    double beta = 0.0;           // radians
    double residual_rel = 1e9;   // ||[Fx, Fy-W]|| / W
    double eps_cap = 0.95;
    int newton_iters = 0;
    PressureSolution sol;        // final pressure field at (eps,beta)
};

struct TrackPoint {
    double g_deg = 0.0;
    double eps = 0.0;
    double beta_deg = 0.0;
    double residual = 0.0;
    bool converged = false;
};

struct ConditionResult {
    int index = 0;
    double W = 0.0, U = 0.0;
    Equilibrium eq;
    // Per-condition feasible circular arcs of theta_g (degrees).
    // Each arc is {start_deg, length_deg}; empty means never feasible.
    std::vector<std::pair<double, double>> arcs;
    // Coarse continuation track, used to seed branch-consistent inspection.
    std::vector<TrackPoint> track;
    double elapsed_ms = 0.0;
    std::string note;
};

struct Segment {
    double start_deg = 0.0;
    double length_deg = 0.0;
};

struct Analysis {
    bool ok = false;
    std::string error;
    std::vector<ConditionResult> conditions;
    std::vector<Segment> segments; // intersection over conditions
    double h_min = 0.0;
    double eps_cap = 0.95;
    double elapsed_ms = 0.0;
    int threads_used = 1;
};

struct InspectResult {
    bool ok = false;
    std::string error;
    double theta_g_deg = 0.0;
    std::vector<ConditionResult> conditions; // eq populated with fine-grid field
    double elapsed_ms = 0.0;
};

// Circular angle utilities.
double wrapPi(double a);
double degToRad(double d);
double radToDeg(double r);
double circDistDeg(double a, double b); // shortest |a-b| on [0,360) circle

// Run one Reynolds solve (active-set CG with Swift-Stieber cavitation).
// p_init / cav_hint are optional warm starts (same grid size).
// cg_tol_override > 0 replaces cfg.cg_tol (used by the hot scan path).
PressureSolution solvePressure(const Config& cfg,
                               double theta_g_rad, double eps, double beta, double U,
                               int ntheta, int nz,
                               const double* p_init = nullptr,
                               const unsigned char* cav_hint = nullptr,
                               int* cg_iter_out = nullptr,
                               double cg_tol_override = -1.0);

// Solve eps,beta equilibrium for one condition at a fixed theta_g on a fixed
// grid. eps_guess/beta_guess may be NaN to request an automatic global start.
// tolOverride <= 0 uses cfg.root_tol; maxIterOverride <= 0 uses cfg.root_maxiter.
// allowGlobal=false restricts to the seeded Newton (used by the hot scan path).
Equilibrium equilibrate(const Config& cfg, const Condition& cond,
                        double theta_g_rad, double eps_cap,
                        int ntheta, int nz,
                        double eps_guess = std::nan(""),
                        double beta_guess = std::nan(""),
                        double tolOverride = -1.0,
                        int maxIterOverride = -1,
                        bool allowGlobal = true,
                        double cgTolOverride = -1.0);

// Number of usable CPUs, honouring cgroup v1/v2 quotas and hardware concurrency.
int availableCpus();

// Full theta_g sweep + endpoint refinement + arc intersection.
Analysis runAnalysis(const Config& cfg, const std::vector<Condition>& conds,
                     double h_min);

// Detailed inspection at one theta_g for all conditions (fine grid).
// Optional per-condition seeds (eps, beta in radians) keep the continuation
// branch used by the sweep; pass nullptr for the automatic physical start.
InspectResult runInspect(const Config& cfg, const std::vector<Condition>& conds,
                          double h_min, double theta_g_deg,
                          bool want_field, int field_ntheta, int field_nz,
                          int field_condition,
                          const std::vector<double>* seed_eps = nullptr,
                          const std::vector<double>* seed_beta_rad = nullptr);

// Subsample a pressure solution onto a display grid (bilinear in theta/z with
// periodic theta). Returns flat p array of size fnt*fnz and axes.
void subsampleField(const PressureSolution& s, int fnt, int fnz,
                    std::vector<double>& out_p,
                    std::vector<double>& out_theta_deg,
                    std::vector<double>& out_z,
                    std::vector<unsigned char>* out_cav = nullptr);

// Arc helpers (angles in degrees, arcs as start + positive length <= 360).
std::vector<std::pair<double,double>> intersectArcs(
    const std::vector<std::vector<std::pair<double,double>>>& all);
bool angleInArcs(double ang_deg, const std::vector<std::pair<double,double>>& arcs,
                 double tol_deg = 1e-9);

} // namespace bearing

#endif
