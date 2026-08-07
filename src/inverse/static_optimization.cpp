#include "inverse/static_optimization.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace biomech::inverse {
namespace {

// Solve the small dense PD system N x = c in place (Gaussian elimination with
// partial pivoting). N is n x n row-major; returns false only if it is
// numerically singular (should not happen -- the caller adds epsilon*W so N is
// strictly positive definite). x is written into `c`.
bool solve_dense(std::vector<double>& N, std::vector<double>& c, int n) {
    for (int col = 0; col < n; ++col) {
        // Partial pivot.
        int piv = col;
        double best = std::fabs(N[static_cast<size_t>(col) * n + col]);
        for (int r = col + 1; r < n; ++r) {
            const double v = std::fabs(N[static_cast<size_t>(r) * n + col]);
            if (v > best) { best = v; piv = r; }
        }
        if (best < 1e-300) return false;
        if (piv != col) {
            for (int k = 0; k < n; ++k)
                std::swap(N[static_cast<size_t>(col) * n + k], N[static_cast<size_t>(piv) * n + k]);
            std::swap(c[col], c[piv]);
        }
        const double d = N[static_cast<size_t>(col) * n + col];
        for (int r = col + 1; r < n; ++r) {
            const double f = N[static_cast<size_t>(r) * n + col] / d;
            if (f == 0.0) continue;
            for (int k = col; k < n; ++k)
                N[static_cast<size_t>(r) * n + k] -= f * N[static_cast<size_t>(col) * n + k];
            c[r] -= f * c[col];
        }
    }
    // Back-substitution.
    for (int r = n - 1; r >= 0; --r) {
        double s = c[r];
        for (int k = r + 1; k < n; ++k) s -= N[static_cast<size_t>(r) * n + k] * c[k];
        c[r] = s / N[static_cast<size_t>(r) * n + r];
    }
    return true;
}

} // namespace

StaticOptResult solve_static_optimization(const double* A, int n_rows, int n_cols,
                                          const double* b, const double* weights,
                                          double* out_activation,
                                          const StaticOptOptions& opts) {
    StaticOptResult res;
    if (n_cols <= 0 || !out_activation) return res;
    for (int i = 0; i < n_cols; ++i) out_activation[i] = 0.0;
    if (n_rows <= 0 || !A || !b) {
        res.feasible = true; // no constraints -> minimum-effort is all-zero
        return res;
    }

    const size_t m = static_cast<size_t>(n_rows);
    const size_t n = static_cast<size_t>(n_cols);
    auto w = [&](int i) { return weights ? weights[i] : 1.0; };
    auto Aval = [&](int j, int i) { return A[static_cast<size_t>(j) * n + static_cast<size_t>(i)]; };
    const double eps = opts.epsilon > 0.0 ? opts.epsilon : 1e-9;

    // Bound-constrained least squares (BVLS active set):
    //   minimize || A a - b ||^2 + eps * sum_i w_i a_i^2 ,  a in [0,1].
    // The eps*W term makes every free-variable normal matrix strictly PD, so the
    // per-iteration direct solve is always well-defined -- even for a rank-
    // deficient A or an infeasible target (then it returns the least-squares
    // projection). Standard drop (clamp a violated free var to its bound) + add
    // (release a bound var whose gradient points inward) loop; each step changes
    // one variable's set, so it terminates.
    enum State : int { FREE = 0, AT_LO = 1, AT_HI = 2 };
    std::vector<int> st(n, FREE);
    std::vector<double> a(n, 0.0);

    std::vector<int> Fidx;
    std::vector<double> N, c, af;
    const int max_it = std::max(opts.max_iterations, 4 * n_cols + 20);

    int it = 0;
    for (; it < max_it; ++it) {
        Fidx.clear();
        for (int i = 0; i < n_cols; ++i)
            if (st[i] == FREE) Fidx.push_back(i);
        const int nf = static_cast<int>(Fidx.size());

        if (nf > 0) {
            // Normal equations on the free set: N = A_F^T A_F + eps diag(w_F),
            // c = A_F^T (b - A_B a_B).
            N.assign(static_cast<size_t>(nf) * nf, 0.0);
            c.assign(static_cast<size_t>(nf), 0.0);
            for (int p = 0; p < nf; ++p) {
                const int ip = Fidx[p];
                for (int q = p; q < nf; ++q) {
                    const int iq = Fidx[q];
                    double s = 0.0;
                    for (int j = 0; j < n_rows; ++j) s += Aval(j, ip) * Aval(j, iq);
                    if (p == q) s += eps * w(ip);
                    N[static_cast<size_t>(p) * nf + q] = s;
                    N[static_cast<size_t>(q) * nf + p] = s;
                }
                double cj = 0.0;
                for (int j = 0; j < n_rows; ++j) {
                    double bj = b[j];
                    for (int i = 0; i < n_cols; ++i)
                        if (st[i] == AT_HI) bj -= Aval(j, i) * 1.0; // a_lo == 0 contributes nothing
                    cj += Aval(j, ip) * bj;
                }
                c[static_cast<size_t>(p)] = cj;
            }
            af = c;
            if (!solve_dense(N, af, nf)) break;

            // Clamp the most-violated free variable, if any.
            int worst = -1;
            double worst_mag = 0.0;
            int worst_bound = AT_LO;
            for (int p = 0; p < nf; ++p) {
                const double v = af[p];
                if (v < -1e-15 && (-v) > worst_mag) { worst_mag = -v; worst = p; worst_bound = AT_LO; }
                else if (v > 1.0 + 1e-15 && (v - 1.0) > worst_mag) {
                    worst_mag = v - 1.0; worst = p; worst_bound = AT_HI;
                }
            }
            if (worst >= 0) {
                const int iw = Fidx[worst];
                st[iw] = worst_bound;
                a[iw] = (worst_bound == AT_HI) ? 1.0 : 0.0;
                continue;
            }
            // All free variables are within bounds: accept them.
            for (int p = 0; p < nf; ++p) a[Fidx[p]] = af[p];
        }

        // Optimality (add step): a bound variable may want to move inward. Its
        // KKT sign is the objective gradient g_i = 2 A[:,i]^T (A a - b) + 2 eps w_i a_i
        // (the constant factor 2 is irrelevant to the sign). Release the one that
        // most violates its bound's sign condition (lower: g<0; upper: g>0).
        // Compute residual Aa - b once.
        std::vector<double> Aa_b(m, 0.0);
        for (int j = 0; j < n_rows; ++j) {
            double s = 0.0;
            for (int i = 0; i < n_cols; ++i) s += Aval(j, i) * a[i];
            Aa_b[static_cast<size_t>(j)] = s - b[j];
        }
        int release = -1;
        double best = 1e-9; // threshold to avoid chattering on numerical noise
        for (int i = 0; i < n_cols; ++i) {
            if (st[i] == FREE) continue;
            double g = eps * w(i) * a[i];
            for (int j = 0; j < n_rows; ++j) g += Aval(j, i) * Aa_b[static_cast<size_t>(j)];
            if (st[i] == AT_LO && -g > best) { best = -g; release = i; }
            else if (st[i] == AT_HI && g > best) { best = g; release = i; }
        }
        if (release < 0) break; // KKT satisfied -> optimum
        st[release] = FREE;
    }

    // Final activation + residual.
    double rr = 0.0;
    for (int i = 0; i < n_cols; ++i) {
        double v = a[i];
        if (v < 0.0) v = 0.0;
        if (v > 1.0) v = 1.0;
        out_activation[i] = v;
    }
    for (int j = 0; j < n_rows; ++j) {
        double s = 0.0;
        for (int i = 0; i < n_cols; ++i) s += Aval(j, i) * out_activation[i];
        const double e = s - b[j];
        rr += e * e;
    }
    res.residual = std::sqrt(rr);
    res.feasible = res.residual <= opts.feasibility_tol;
    res.iterations = it;
    return res;
}

} // namespace biomech::inverse
