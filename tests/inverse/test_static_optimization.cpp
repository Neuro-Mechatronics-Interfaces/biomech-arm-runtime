// test_static_optimization -- verifies the muscle-redundancy QP that resolves an
// inverse-dynamics generalized force into per-actuator activations. Pure math, no
// MuJoCo, so it runs in the MuJoCo-free CI gate alongside the spindle/transport
// tests. This is the behaviour-verifiable half of bio_inverse_activation: the
// MuJoCo-coupled mj_inverse + moment-arm assembly cannot be unit-tested without a
// MuJoCo build, but the solver kernel (given a synthetic moment/gain matrix A and
// target b) can, and is, here -- feasible, redundant, weighted, and infeasible
// (out-of-bounds) cases. Returns nonzero on failure.
#include "inverse/static_optimization.hpp"

#include <cmath>
#include <cstdio>

using namespace biomech::inverse;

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
    StaticOptOptions opt;
    opt.feasibility_tol = 1e-5;

    // --- Feasible, identity map: A = I(2), b = [0.3, 0.7] -> a = b -----------
    {
        const double A[4] = {1, 0, 0, 1};
        const double b[2] = {0.3, 0.7};
        double a[2] = {0, 0};
        StaticOptResult r = solve_static_optimization(A, 2, 2, b, nullptr, a, opt);
        check(r.feasible, "identity map is feasible");
        check_close(a[0], 0.3, 1e-4, "identity a0");
        check_close(a[1], 0.7, 1e-4, "identity a1");
        check_close(r.residual, 0.0, 1e-4, "identity residual ~ 0");
    }

    // --- Redundant (min-effort split): A = [1 1], b = [1] -> a = [0.5, 0.5] --
    {
        const double A[2] = {1, 1};
        const double b[1] = {1.0};
        double a[2] = {0, 0};
        StaticOptResult r = solve_static_optimization(A, 1, 2, b, nullptr, a, opt);
        check(r.feasible, "redundant map is feasible");
        check_close(a[0], 0.5, 1e-3, "redundant splits equally a0");
        check_close(a[1], 0.5, 1e-3, "redundant splits equally a1");
    }

    // --- Weighted redundancy: minimize a0^2 + 4 a1^2 s.t. a0 + a1 = 1 --------
    // Optimum a0 = 4 a1 => a1 = 0.2, a0 = 0.8 (cheaper muscle does more work).
    {
        const double A[2] = {1, 1};
        const double b[1] = {1.0};
        const double w[2] = {1.0, 4.0};
        double a[2] = {0, 0};
        StaticOptResult r = solve_static_optimization(A, 1, 2, b, w, a, opt);
        check(r.feasible, "weighted redundancy feasible");
        check_close(a[0], 0.8, 2e-3, "weighted prefers cheap muscle a0");
        check_close(a[1], 0.2, 2e-3, "weighted loads expensive muscle less a1");
    }

    // --- Antagonist pair, one clamped at the lower bound --------------------
    // A = [2, -1.5] (flexor +, extensor -), target +1: the extensor cannot help
    // produce +torque, so it stays silent (a1 = 0) and the flexor supplies it.
    {
        const double A[2] = {2.0, -1.5};
        const double b[1] = {1.0};
        double a[2] = {0, 0};
        StaticOptResult r = solve_static_optimization(A, 1, 2, b, nullptr, a, opt);
        check(r.feasible, "antagonist target feasible");
        check_close(a[1], 0.0, 1e-4, "antagonist extensor silent");
        check_close(a[0], 0.5, 1e-3, "flexor supplies the whole torque");
    }

    // --- Bounds/selection: A = [1 0], b = [0.5], 2 cols ---------------------
    // Column 1 cannot affect the constraint, so min-effort leaves it at 0.
    {
        const double A[2] = {1, 0};
        const double b[1] = {0.5};
        double a[2] = {0.9, 0.9};
        StaticOptResult r = solve_static_optimization(A, 1, 2, b, nullptr, a, opt);
        check(r.feasible, "selection feasible");
        check_close(a[0], 0.5, 1e-4, "active column takes the target");
        check_close(a[1], 0.0, 1e-4, "uninvolved column driven to 0");
    }

    // --- Infeasible: over capacity. A = [1 1], b = [3] > max sum (2) --------
    {
        const double A[2] = {1, 1};
        const double b[1] = {3.0};
        double a[2] = {0, 0};
        StaticOptResult r = solve_static_optimization(A, 1, 2, b, nullptr, a, opt);
        check(!r.feasible, "over-capacity target is infeasible");
        check_close(a[0], 1.0, 1e-6, "over-capacity saturates a0 at 1");
        check_close(a[1], 1.0, 1e-6, "over-capacity saturates a1 at 1");
        check_close(r.residual, 1.0, 1e-4, "residual = 3 - 2 = 1");
    }

    // --- Infeasible: wrong sign. A = [1], b = [-0.5], a >= 0 ---------------
    {
        const double A[1] = {1.0};
        const double b[1] = {-0.5};
        double a[1] = {0.3};
        StaticOptResult r = solve_static_optimization(A, 1, 1, b, nullptr, a, opt);
        check(!r.feasible, "negative-target-with-nonneg-activation is infeasible");
        check_close(a[0], 0.0, 1e-9, "activation floored at 0");
        check_close(r.residual, 0.5, 1e-6, "residual = |0 - (-0.5)| = 0.5");
    }

    // --- No constraints (n_rows = 0): min-effort is all-zero, feasible ------
    {
        double a[3] = {0.4, 0.4, 0.4};
        StaticOptResult r = solve_static_optimization(nullptr, 0, 3, nullptr, nullptr, a, opt);
        check(r.feasible, "empty constraint set is trivially feasible");
        check_close(a[0] + a[1] + a[2], 0.0, 1e-12, "no-constraint solution is zero");
    }

    if (g_failures == 0) {
        std::printf("test_static_optimization: all checks passed\n");
        return 0;
    }
    std::fprintf(stderr, "test_static_optimization: %d failure(s)\n", g_failures);
    return 1;
}
