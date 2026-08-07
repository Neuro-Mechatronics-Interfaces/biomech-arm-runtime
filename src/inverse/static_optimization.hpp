// static_optimization.hpp -- muscle-redundancy resolver for inverse activation.
//
// A pure, MuJoCo-free bounded quadratic program. Given the actuated relation
//
//     A a = b ,   0 <= a_i <= 1
//
// (A is n_rows x n_cols row-major, b is length n_rows, a is length n_cols), it
// resolves the muscle redundancy by returning the minimum-effort activation
// vector that reproduces the required generalized force:
//
//     minimize   sum_i w_i * a_i^2
//     subject to A a = b ,  0 <= a_i <= 1
//
// with default weights w_i = 1 (i.e. minimize sum a_i^2 -- the OpenSim/CMC
// "activation squared" static-optimization objective). The equality is enforced
// as a least-squares residual softened by a small regularizer `epsilon` that
// selects the least-activation solution across the redundant null space:
//
//     minimize   || A a - b ||^2  +  epsilon * sum_i w_i a_i^2 ,   a in [0,1]
//
// The problem is strictly convex (epsilon > 0), so projected coordinate descent
// (box-projected Gauss-Seidel) converges to the unique optimum. `n_cols` is
// modest (muscle count), so the dense O(iterations * nnz) sweep is cheap and
// allocation-free after the residual buffer. This module is the SAME solver the
// runtime calls after mj_inverse, and it is unit-tested standalone (no MuJoCo),
// which is the only behaviour-verifiable half of the inverse pipeline.
//
// Why fold force capacity into A rather than solve for muscle force directly:
// the caller (Simulator) builds A[j,i] = moment_{i,j} * gain_i and
// b[j] = qfrc_inverse[j] - sum_i moment_{i,j} * bias_i, so the decision variable
// is the activation a_i in [0,1] and the muscle force-length-velocity gain and
// passive bias are already baked in. Keeping A/b as the interface makes the QP a
// self-contained, testable, MuJoCo-independent kernel (see docs/inverse_activation.md).
#ifndef BIOMECH_INVERSE_STATIC_OPTIMIZATION_HPP
#define BIOMECH_INVERSE_STATIC_OPTIMIZATION_HPP

#include <vector>

namespace biomech::inverse {

struct StaticOptOptions {
    // Regularizer that ties the redundant null space toward minimum activation.
    // Small relative to typical column norms so it barely perturbs the equality.
    double epsilon = 1e-6;
    // Convergence: stop when the largest per-coordinate step in a full sweep is
    // below this, or after max_iterations sweeps.
    double convergence_tol = 1e-12;
    int max_iterations = 500;
    // Feasibility verdict: the target is reported feasible when the final
    // 2-norm residual ||A a - b|| is <= feasibility_tol. The runtime passes a
    // tolerance scaled to the generalized-force magnitude (see Simulator).
    double feasibility_tol = 1e-6;
};

struct StaticOptResult {
    bool feasible = false; // residual <= feasibility_tol
    double residual = 0.0; // ||A a - b||_2 at the returned a
    int iterations = 0;    // sweeps performed
};

// Solve the bounded QP above. `A` is row-major n_rows x n_cols; `b` length
// n_rows; `weights` length n_cols (may be null => all 1). `out_activation`
// (length n_cols) receives the clamped optimum in [0,1] -- it is ALWAYS written,
// even when infeasible, so a caller can inspect the best-effort activation and
// the residual together. Degenerate columns (near-zero A column and near-zero
// weight) are left at 0.
StaticOptResult solve_static_optimization(const double* A, int n_rows, int n_cols,
                                          const double* b, const double* weights,
                                          double* out_activation,
                                          const StaticOptOptions& opts = {});

} // namespace biomech::inverse

#endif // BIOMECH_INVERSE_STATIC_OPTIMIZATION_HPP
