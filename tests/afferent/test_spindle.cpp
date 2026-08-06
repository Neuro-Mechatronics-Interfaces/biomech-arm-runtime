// test_spindle -- verifies the Prochazka & Gorassini (1998) group-Ia spindle
// firing-rate model. Pure math, no MuJoCo dependency, so it runs in the same CI
// gate as the transport and substep-scheduler tests. Returns nonzero on failure.
//
// Properties under test (equation references are to J. Physiol. 507.1, 1998):
//   * kDisabled produces no estimate (NaN) and ia_enabled() is false;
//   * at rest (v=0, L=L_ref, gamma=1) firing equals the static fusimotor bias
//     (the paper's 82 imp/s offset for the default hamstring params);
//   * the velocity term is the power law k_v*v^p_v (Model E: 4.3*v^0.6);
//   * velocity is rectified -- shortening adds no primary velocity response;
//   * the length term (Model F, the Fig. 7 low-velocity component) adds k_l*dL;
//   * fusimotor gamma scales the bias; gamma=0 lets a resting spindle fall silent;
//   * kLinkedEmg adds the alpha/EMG-linked dynamic term (+k_emg*EMG);
//   * the rate is floored at 0 and saturates at rate_max.
#include "afferent/spindle.hpp"

#include <cmath>
#include <cstdio>

using namespace biomech::afferent;

namespace {
int g_failures = 0;

void check(bool cond, const char* msg) {
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        ++g_failures;
    }
}

void check_close(double got, double want, double tol, const char* msg) {
    if (!(std::fabs(got - want) <= tol)) {
        std::fprintf(stderr, "FAIL: %s (got %.6f, want %.6f, tol %.6f)\n", msg, got, want, tol);
        ++g_failures;
    }
}
} // namespace

int main() {
    const SpindleParams p; // defaults = hamstring Model F: 4.3*v^0.6 + 2*(L-Lref) + 82

    // --- Gating on fusimotor mode -----------------------------------------
    check(!ia_enabled(FusimotorMode::kDisabled), "kDisabled is not enabled");
    check(ia_enabled(FusimotorMode::kStaticBias), "kStaticBias is enabled");
    {
        SpindleInput in;
        const double r = ia_rate(p, in, FusimotorMode::kDisabled);
        check(std::isnan(r), "disabled mode returns NaN");
    }

    // --- Rest: v=0, L=L_ref, full fusimotor -> pure static bias (82) -------
    {
        SpindleInput in;
        in.length = p.l_ref;
        in.velocity = 0.0;
        in.fusimotor = 1.0;
        const double r = ia_rate(p, in, FusimotorMode::kStaticBias);
        check_close(r, p.bias, 1e-9, "rest firing equals static bias");
    }

    // --- Velocity power law: 4.3 * 100^0.6 + 82 (cf. peak ~150 in Figs 2-3) -
    {
        const double vt = velocity_term(p, 100.0);
        check_close(vt, 4.3 * std::pow(100.0, 0.6), 1e-9, "velocity term is k_v*v^p_v");
        SpindleInput in;
        in.length = p.l_ref;
        in.velocity = 100.0;
        in.fusimotor = 1.0;
        const double r = ia_rate(p, in, FusimotorMode::kStaticBias);
        check_close(r, 4.3 * std::pow(100.0, 0.6) + 82.0, 1e-9, "rate = vel term + bias at L_ref");
    }

    // --- Velocity is monotonic increasing over stretch --------------------
    {
        double prev = -1.0;
        bool mono = true;
        for (double v = 0.0; v <= 200.0; v += 10.0) {
            const double vt = velocity_term(p, v);
            if (vt < prev) mono = false;
            prev = vt;
        }
        check(mono, "velocity term is monotonic non-decreasing in stretch velocity");
    }

    // --- Rectification: shortening (v<0) adds no velocity response ---------
    {
        check_close(velocity_term(p, -50.0), 0.0, 1e-12, "rectified velocity term is 0 for shortening");
        SpindleInput in;
        in.length = p.l_ref;
        in.velocity = -50.0;
        in.fusimotor = 1.0;
        const double r = ia_rate(p, in, FusimotorMode::kStaticBias);
        check_close(r, p.bias, 1e-9, "shortening leaves only the bias term");
    }

    // --- Signed power law when rectification is disabled ------------------
    {
        SpindleParams sp = p;
        sp.rectify_velocity = false;
        const double up = velocity_term(sp, 25.0);
        const double dn = velocity_term(sp, -25.0);
        check_close(dn, -up, 1e-9, "signed power law is antisymmetric when unrectified");
    }

    // --- Length term (Model F / Fig. 7): +k_l per unit stretch above L_ref -
    {
        SpindleInput in;
        in.velocity = 0.0;
        in.fusimotor = 1.0;
        in.length = p.l_ref + 5.0; // 5 mm of static stretch
        const double r = ia_rate(p, in, FusimotorMode::kStaticBias);
        check_close(r, p.bias + p.k_l * 5.0, 1e-9, "static stretch adds k_l*dL (length term)");
    }

    // --- Fusimotor scaling: gamma=0 lets a resting spindle fall silent -----
    {
        SpindleInput in;
        in.length = p.l_ref;
        in.velocity = 0.0;
        in.fusimotor = 0.0;
        const double r = ia_rate(p, in, FusimotorMode::kStaticBias);
        check_close(r, 0.0, 1e-9, "zero fusimotor + rest -> silent (0)");

        in.fusimotor = 0.5;
        const double r2 = ia_rate(p, in, FusimotorMode::kStaticBias);
        check_close(r2, 0.5 * p.bias, 1e-9, "fusimotor scales the static bias");
    }

    // --- Linked-EMG dynamic fusimotor term (+k_emg*EMG) -------------------
    {
        SpindleInput in;
        in.length = p.l_ref;
        in.velocity = 0.0;
        in.fusimotor = 1.0;
        in.emg = 0.4;
        const double linked = ia_rate(p, in, FusimotorMode::kLinkedEmg);
        const double staticonly = ia_rate(p, in, FusimotorMode::kStaticBias);
        check_close(linked - staticonly, p.k_emg * 0.4, 1e-9, "linked mode adds k_emg*EMG");
        // EMG is rectified: negative EMG contributes nothing.
        in.emg = -1.0;
        check_close(ia_rate(p, in, FusimotorMode::kLinkedEmg), p.bias, 1e-9, "negative EMG ignored");
    }

    // --- Floor at 0 and saturation at rate_max ----------------------------
    {
        SpindleParams sp = p;
        sp.l_ref = 100.0;      // large reference so a short length drives rate negative
        SpindleInput in;
        in.length = 0.0;       // far below reference -> big negative length term
        in.velocity = 0.0;
        in.fusimotor = 0.0;
        check_close(ia_rate(sp, in, FusimotorMode::kStaticBias), 0.0, 1e-12, "rate floored at 0");

        SpindleInput hot;
        hot.length = sp.l_ref;
        hot.velocity = 1e9;    // absurd stretch velocity
        hot.fusimotor = 1.0;
        check_close(ia_rate(sp, hot, FusimotorMode::kStaticBias), sp.rate_max, 1e-6,
                    "rate saturates at rate_max");
    }

    if (g_failures == 0) {
        std::printf("test_spindle: all checks passed\n");
        return 0;
    }
    std::fprintf(stderr, "test_spindle: %d failure(s)\n", g_failures);
    return 1;
}
