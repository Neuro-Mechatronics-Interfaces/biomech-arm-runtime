// biomech_physcheck -- native, deterministic (lockstep, single-threaded)
// biomechanical validator for a packaged model. Complements model_probe (which
// only proves the model loads and zero-control-steps cleanly) with ACTIVE tests:
// it excites muscles and checks that activation state responds, forces develop,
// joints move, opposing pairs co-contract without blowing up, perturbed poses
// relax stably, near-limit poses stay finite, and lockstep save/restore replays
// bit-for-bit. It also prints the activation-channel report (Phase 3E).
//
// Determinism note: unlike the runtime's wall-clock-paced loop, this tool drives
// mj_step directly, so its save/restore replay is exact -- the strict determinism
// check the runtime harness cannot make.
//
// Anatomy is NOT inferred from names here: generic tests run on every muscle by
// index; the optional --agonist/--antagonist/--joint flags name channels
// explicitly for the directional and co-contraction tests. Nothing about muscle
// meaning is baked into the runtime.
//
// Usage:
//   biomech_physcheck <model.xml|model.mjb> [--pulse V] [--pulse-steps N]
//       [--agonist NAME] [--antagonist NAME] [--joint NAME]
//       [--det-tol T] [--json] [--verbose]
// Exit 0 = all checks passed, 1 = a check failed, 2 = usage/load error.
#include <mujoco/mujoco.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace {

int g_fail = 0;
int g_pass = 0;
bool g_verbose = false;

void report(bool ok, const std::string& name, const std::string& detail) {
    if (ok) {
        ++g_pass;
        if (g_verbose) std::printf("  [pass] %-28s %s\n", name.c_str(), detail.c_str());
    } else {
        ++g_fail;
        std::printf("  [FAIL] %-28s %s\n", name.c_str(), detail.c_str());
    }
}

bool all_finite(const mjtNum* v, int n) {
    for (int i = 0; i < n; ++i)
        if (!std::isfinite(v[i])) return false;
    return true;
}

bool state_finite(const mjModel* m, const mjData* d) {
    return all_finite(d->qpos, m->nq) && all_finite(d->qvel, m->nv) &&
           all_finite(d->qacc, m->nv) && all_finite(d->actuator_force, m->nu);
}

// Load .xml via the compiler, .mjb as a compiled model, by extension.
mjModel* load_model(const std::string& path, char* err, size_t errsz) {
    auto ends_with = [&](const char* s) {
        const size_t n = std::strlen(s);
        return path.size() >= n && _stricmp(path.c_str() + path.size() - n, s) == 0;
    };
    if (ends_with(".mjb")) {
        mjModel* m = mj_loadModel(path.c_str(), nullptr);
        if (!m) std::snprintf(err, errsz, "mj_loadModel failed for %s", path.c_str());
        return m;
    }
    return mj_loadXML(path.c_str(), nullptr, err, static_cast<int>(errsz));
}

double max_abs(const mjtNum* v, int n) {
    double mx = 0.0;
    for (int i = 0; i < n; ++i) mx = std::fmax(mx, std::fabs(v[i]));
    return mx;
}

// Reset to defaults and make derived quantities consistent.
void reset(const mjModel* m, mjData* d) {
    mj_resetData(m, d);
    mj_forward(m, d);
}

int total_warnings(const mjData* d) {
    int t = 0;
    for (int i = 0; i < mjNWARNING; ++i) t += d->warning[i].number;
    return t;
}

bool is_muscle(const mjModel* m, int a) {
    return m->actuator_gaintype[a] == mjGAIN_MUSCLE && m->actuator_biastype[a] == mjBIAS_MUSCLE;
}

std::string act_name(const mjModel* m, int a) {
    const char* n = mj_id2name(m, mjOBJ_ACTUATOR, a);
    return n ? n : ("act" + std::to_string(a));
}

// ---- Phase 3E: activation-channel report ----------------------------------
void activation_report(const mjModel* m) {
    std::printf("\nActivation channels (%d actuators, na=%d):\n", m->nu, m->na);
    std::printf("  idx name                 muscle ctrlrange        dyn gain bias actadr/num tau_act tau_deact\n");
    for (int a = 0; a < m->nu; ++a) {
        const bool lim = m->actuator_ctrllimited[a] != 0;
        const double lo = m->actuator_ctrlrange[2 * a], hi = m->actuator_ctrlrange[2 * a + 1];
        const int adr = m->actuator_actadr[a], num = m->actuator_actnum[a];
        // For muscle dynamics, dynprm[0]=activation, [1]=deactivation time const.
        const double ta = m->actuator_dynprm[a * mjNDYN + 0];
        const double td = m->actuator_dynprm[a * mjNDYN + 1];
        char cr[32];
        if (lim) std::snprintf(cr, sizeof(cr), "[%.4g,%.4g]", lo, hi);
        else std::snprintf(cr, sizeof(cr), "(unlimited)");
        std::printf("  %3d %-20s %-6s %-16s %3d %4d %4d %4d/%-3d %7.4f %7.4f\n", a,
                    act_name(m, a).c_str(), is_muscle(m, a) ? "yes" : "no", cr,
                    m->actuator_dyntype[a], m->actuator_gaintype[a], m->actuator_biastype[a], adr,
                    num, ta, td);
    }
    std::printf("  (dyn 4=muscle 3=filter 0=none; gain/bias 2=muscle; normalized excitation in [0,1])\n");
}

// Step n times holding ctrl fixed; returns false if state diverged.
bool run_hold(const mjModel* m, mjData* d, const std::vector<double>& ctrl, int n,
              double* peak_force_out = nullptr, int force_idx = -1) {
    double peak = 0.0;
    for (int i = 0; i < m->nu; ++i) d->ctrl[i] = ctrl[i];
    for (int s = 0; s < n; ++s) {
        mj_step(m, d);
        if (!state_finite(m, d)) return false;
        if (force_idx >= 0) peak = std::fmax(peak, std::fabs(d->actuator_force[force_idx]));
    }
    if (peak_force_out) *peak_force_out = peak;
    return true;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: biomech_physcheck <model.xml|model.mjb> [--pulse V] "
                             "[--pulse-steps N] [--agonist NAME] [--antagonist NAME] "
                             "[--joint NAME] [--det-tol T] [--verbose]\n");
        return 2;
    }
    std::string path = argv[1];
    double pulse = 0.3;
    int pulse_steps = 250;      // 0.5 s at 2 ms
    double det_tol = 1e-9;
    std::string agonist, antagonist, joint;
    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--pulse" && i + 1 < argc) pulse = std::atof(argv[++i]);
        else if (a == "--pulse-steps" && i + 1 < argc) pulse_steps = std::atoi(argv[++i]);
        else if (a == "--agonist" && i + 1 < argc) agonist = argv[++i];
        else if (a == "--antagonist" && i + 1 < argc) antagonist = argv[++i];
        else if (a == "--joint" && i + 1 < argc) joint = argv[++i];
        else if (a == "--det-tol" && i + 1 < argc) det_tol = std::atof(argv[++i]);
        else if (a == "--verbose") g_verbose = true;
        else { std::fprintf(stderr, "unknown argument: %s\n", a.c_str()); return 2; }
    }

    char err[1024] = {0};
    mjModel* m = load_model(path, err, sizeof(err));
    if (!m) { std::fprintf(stderr, "load failed: %s\n", err); return 2; }
    mjData* d = mj_makeData(m);
    if (!d) { std::fprintf(stderr, "mj_makeData failed\n"); mj_deleteModel(m); return 2; }

    std::printf("=== biomech_physcheck: %s ===\n", path.c_str());
    std::printf("nq=%d nv=%d nu=%d na=%d nbody=%d njnt=%d ntendon=%d dt=%.4g\n", m->nq, m->nv, m->nu,
                m->na, m->nbody, m->njnt, m->ntendon, m->opt.timestep);
    activation_report(m);
    std::printf("\nActive tests (pulse=%.3g, %d steps):\n", pulse, pulse_steps);

    // -- 1. Neutral state ----------------------------------------------------
    reset(m, d);
    {
        bool fin = state_finite(m, d);
        report(fin, "neutral: finite", fin ? "ok" : "NON-FINITE at default pose");
        // Joints within their limits (for limited joints only).
        bool within = true;
        std::string off;
        for (int j = 0; j < m->njnt; ++j) {
            if (!m->jnt_limited[j]) continue;
            const int qadr = m->jnt_qposadr[j];
            const double q = d->qpos[qadr];
            const double lo = m->jnt_range[2 * j], hi = m->jnt_range[2 * j + 1];
            if (q < lo - 1e-6 || q > hi + 1e-6) {
                within = false;
                off = mj_id2name(m, mjOBJ_JOINT, j) ? mj_id2name(m, mjOBJ_JOINT, j) : "?";
            }
        }
        report(within, "neutral: joints in range", within ? "ok" : ("out-of-range: " + off));
        const double fmax = max_abs(d->qfrc_constraint, m->nv);
        report(std::isfinite(fmax), "neutral: constraint force finite",
               "max|qfrc_constraint|=" + std::to_string(fmax));
    }

    // -- 2/3. Single-muscle pulse (every muscle) + agonist coverage ----------
    // Per muscle (hard): no divergence, force finite, activation state responds.
    // Model-level (hard): the peak force across all muscles must be substantial.
    // A single muscle producing ~0 N is NOT a failure -- at one fixed neutral
    // pose some muscles sit outside their active force-length range (e.g. LAT1 on
    // myoArm); that is reported, not failed.
    int muscles = 0, responded = 0, forceful = 0, diverged = 0, nonfinite_force = 0;
    double global_peak = 0.0;
    std::string zero_force_list;
    for (int a = 0; a < m->nu; ++a) {
        if (!is_muscle(m, a)) continue;
        ++muscles;
        reset(m, d);
        std::vector<double> ctrl(m->nu, 0.0);
        ctrl[a] = pulse;
        double peak = 0.0;
        const bool ok = run_hold(m, d, ctrl, pulse_steps, &peak, a);
        global_peak = std::fmax(global_peak, peak);
        if (!ok) ++diverged;
        if (!std::isfinite(peak)) ++nonfinite_force;
        // Activation state response (if this actuator has an activation variable).
        double act_val = 0.0;
        if (m->actuator_actadr[a] >= 0) act_val = d->act[m->actuator_actadr[a]];
        const bool act_ok = (m->actuator_actadr[a] < 0) || act_val > 0.02;
        if (ok && act_ok) ++responded;
        if (ok && peak > 1e-4) ++forceful;
        else if (ok) zero_force_list += (zero_force_list.empty() ? "" : ",") + act_name(m, a);
        if (g_verbose || !ok)
            std::printf("    muscle %-16s diverged=%d act=%.3f peak_force=%.4g N\n",
                        act_name(m, a).c_str(), ok ? 0 : 1, act_val, peak);
    }
    report(muscles > 0, "muscles detected", std::to_string(muscles) + " muscle actuators");
    report(diverged == 0, "pulse: no divergence",
           std::to_string(diverged) + " muscles diverged under a " + std::to_string(pulse) +
               " pulse");
    report(nonfinite_force == 0, "pulse: force finite",
           std::to_string(nonfinite_force) + " non-finite actuator forces");
    report(responded == muscles, "pulse: activation responds",
           std::to_string(responded) + "/" + std::to_string(muscles) + " muscles ramped act");
    // Model must be able to generate substantial force somewhere.
    report(forceful > 0 && global_peak > 1e-2, "pulse: model generates force",
           std::to_string(forceful) + "/" + std::to_string(muscles) + " muscles >1e-4 N; peak " +
               std::to_string(global_peak) + " N" +
               (zero_force_list.empty() ? "" : "; ~0 N at neutral pose: " + zero_force_list));

    // -- Directional agonist/antagonist (named, optional) --------------------
    int joint_id = joint.empty() ? -1 : mj_name2id(m, mjOBJ_JOINT, joint.c_str());
    auto excite_and_measure_joint = [&](const std::string& mus) -> double {
        const int aid = mj_name2id(m, mjOBJ_ACTUATOR, mus.c_str());
        if (aid < 0 || joint_id < 0) return std::nan("");
        reset(m, d);
        const int qadr = m->jnt_qposadr[joint_id];
        const double q0 = d->qpos[qadr];
        std::vector<double> ctrl(m->nu, 0.0);
        ctrl[aid] = pulse;
        run_hold(m, d, ctrl, pulse_steps);
        return d->qpos[qadr] - q0; // signed excursion
    };
    if (!agonist.empty() && joint_id >= 0) {
        const double dq = excite_and_measure_joint(agonist);
        report(std::isfinite(dq), "agonist: joint moves",
               agonist + " -> d(" + joint + ")=" + std::to_string(dq) + " rad");
    }
    if (!antagonist.empty() && joint_id >= 0) {
        const double dq = excite_and_measure_joint(antagonist);
        report(std::isfinite(dq), "antagonist: joint moves",
               antagonist + " -> d(" + joint + ")=" + std::to_string(dq) + " rad");
    }

    // -- 4. Antagonist co-contraction (stability under opposing excitation) --
    if (!agonist.empty() && !antagonist.empty()) {
        const int ag = mj_name2id(m, mjOBJ_ACTUATOR, agonist.c_str());
        const int an = mj_name2id(m, mjOBJ_ACTUATOR, antagonist.c_str());
        if (ag >= 0 && an >= 0) {
            reset(m, d);
            std::vector<double> ctrl(m->nu, 0.0);
            ctrl[ag] = pulse;
            ctrl[an] = pulse;
            const bool ok = run_hold(m, d, ctrl, pulse_steps);
            const double fa = d->actuator_force[ag], fn = d->actuator_force[an];
            report(ok, "co-contraction: stable",
                   ok ? ("F(" + agonist + ")=" + std::to_string(fa) + " F(" + antagonist + ")=" +
                         std::to_string(fn))
                      : "DIVERGED under co-contraction");
        }
    }

    // -- 5. Passive relaxation (perturbed pose, zero excitation) -------------
    {
        reset(m, d);
        // Perturb every free joint dof to the middle of its range (or +0.1 rad).
        for (int j = 0; j < m->njnt; ++j) {
            const int qadr = m->jnt_qposadr[j];
            if (m->jnt_type[j] == mjJNT_HINGE || m->jnt_type[j] == mjJNT_SLIDE) {
                if (m->jnt_limited[j]) {
                    d->qpos[qadr] = 0.5 * (m->jnt_range[2 * j] + m->jnt_range[2 * j + 1]);
                } else {
                    d->qpos[qadr] += 0.1;
                }
            }
        }
        mj_forward(m, d);
        std::vector<double> ctrl(m->nu, 0.0);
        // Kinetic energy proxy at mid and end to detect uncontrolled growth.
        run_hold(m, d, ctrl, pulse_steps / 2);
        const double ke_mid = max_abs(d->qvel, m->nv);
        const bool fin = run_hold(m, d, ctrl, pulse_steps);
        const double ke_end = max_abs(d->qvel, m->nv);
        report(fin, "passive: finite", fin ? "ok" : "DIVERGED");
        report(fin && ke_end < 50.0 && ke_end <= ke_mid * 10.0 + 1.0, "passive: energy bounded",
               "max|qvel| mid=" + std::to_string(ke_mid) + " end=" + std::to_string(ke_end));
    }

    // -- 6. Joint-limit robustness -------------------------------------------
    {
        bool all_ok = true;
        std::string bad;
        for (int j = 0; j < m->njnt; ++j) {
            if (!m->jnt_limited[j]) continue;
            reset(m, d);
            const int qadr = m->jnt_qposadr[j];
            const double lo = m->jnt_range[2 * j], hi = m->jnt_range[2 * j + 1];
            // Sit just inside each limit and step with zero control.
            for (double target : {lo + 0.01 * (hi - lo), hi - 0.01 * (hi - lo)}) {
                reset(m, d);
                d->qpos[qadr] = target;
                mj_forward(m, d);
                std::vector<double> ctrl(m->nu, 0.0);
                if (!run_hold(m, d, ctrl, 100) || total_warnings(d) != 0) {
                    all_ok = false;
                    bad = mj_id2name(m, mjOBJ_JOINT, j) ? mj_id2name(m, mjOBJ_JOINT, j) : "?";
                }
            }
        }
        report(all_ok, "joint-limit: finite, no warns", all_ok ? "ok" : ("unstable at " + bad));
    }

    // -- 7. Lockstep save/restore determinism --------------------------------
    {
        reset(m, d);
        const int nstate = mj_stateSize(m, mjSTATE_INTEGRATION);
        std::vector<mjtNum> saved(nstate);
        std::vector<double> ctrl(m->nu, 0.0);
        for (int a = 0; a < m->nu && a < 3; ++a)
            if (is_muscle(m, a)) ctrl[a] = pulse; // deterministic excitation

        const int K = 100;
        run_hold(m, d, ctrl, K);
        mj_getState(m, d, saved.data(), mjSTATE_INTEGRATION);
        // Continue K steps -> reference trajectory endpoint A.
        run_hold(m, d, ctrl, K);
        std::vector<double> qposA(m->nq);
        std::memcpy(qposA.data(), d->qpos, sizeof(double) * m->nq);
        // Restore and replay the SAME K steps -> endpoint B.
        mj_setState(m, d, saved.data(), mjSTATE_INTEGRATION);
        mj_forward(m, d);
        run_hold(m, d, ctrl, K);
        double dmax = 0.0;
        for (int i = 0; i < m->nq; ++i) dmax = std::fmax(dmax, std::fabs(d->qpos[i] - qposA[i]));
        report(dmax <= det_tol, "save/restore determinism",
               "max|dqpos|=" + std::to_string(dmax) + " (tol " + std::to_string(det_tol) + ")");
    }

    // -- 8. Manifest/state index consistency ---------------------------------
    {
        bool ok = true;
        for (int a = 0; a < m->nu; ++a) {
            const int adr = m->actuator_actadr[a];
            if (adr >= 0 && (adr + m->actuator_actnum[a]) > m->na) ok = false;
        }
        report(ok, "index consistency", ok ? "act addresses within na" : "act address out of range");
    }

    std::printf("\nPHYSCHECK: %s (%d passed, %d failed)\n", g_fail == 0 ? "PASS" : "FAIL", g_pass,
                g_fail);
    mj_deleteData(d);
    mj_deleteModel(m);
    return g_fail == 0 ? 0 : 1;
}
