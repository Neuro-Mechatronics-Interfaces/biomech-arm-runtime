#include "inverse/kinematic_fit.hpp"

#include <cmath>
#include <vector>

namespace biomech::inverse {
namespace {

constexpr double kDepthEps = 1e-9;

// Rows of residual/Jacobian a single point contributes in a given space (before
// the in-front-of-camera check for IMAGE_2D).
int rows_for_space(FitSpace space) { return space == FitSpace::kImage2D ? 2 : 3; }

// Build the residual r (length `rows`) and the projection Jacobian Jp (rows x nv,
// row-major) for one point. Returns the number of rows actually produced (0 if the
// point is unusable, e.g. behind an IMAGE_2D camera). `scratch_jp` must hold at
// least rows_for_space(space) * nv doubles.
int build_point(const FitPoint& p, int nv, FitSpace space, const FitCamera* cam, double* r,
                double* jp) {
    if (space == FitSpace::kWorld3D) {
        for (int a = 0; a < 3; ++a) {
            r[a] = p.obs[a] - p.world_pos[a];
            for (int c = 0; c < nv; ++c) jp[a * nv + c] = p.jac[a * nv + c];
        }
        return 3;
    }

    // IMAGE_2D: project and chain the pinhole Jacobian through the world Jacobian.
    double uv[2];
    double z = 0.0;
    if (!cam || !project_pinhole(*cam, p.world_pos, uv, &z) || z <= kDepthEps) return 0;
    r[0] = p.obs[0] - uv[0];
    r[1] = p.obs[1] - uv[1];

    // Camera-frame coordinates Xc = R_cw * Xw + t_cw.
    double xc[3];
    for (int i = 0; i < 3; ++i) {
        xc[i] = cam->t_cw[i];
        for (int k = 0; k < 3; ++k) xc[i] += cam->R_cw[i * 3 + k] * p.world_pos[k];
    }
    const double inv_z = 1.0 / xc[2];
    const double inv_z2 = inv_z * inv_z;
    // d(u,v)/dXc (2x3), OpenCV pinhole.
    const double dproj[2][3] = {
        {cam->fx * inv_z, 0.0, -cam->fx * xc[0] * inv_z2},
        {0.0, cam->fy * inv_z, -cam->fy * xc[1] * inv_z2},
    };
    // Jp = dproj (2x3) * R_cw (3x3) * Jw (3xnv). First M = dproj * R_cw (2x3).
    double m[2][3];
    for (int a = 0; a < 2; ++a)
        for (int k = 0; k < 3; ++k) {
            double s = 0.0;
            for (int j = 0; j < 3; ++j) s += dproj[a][j] * cam->R_cw[j * 3 + k];
            m[a][k] = s;
        }
    for (int a = 0; a < 2; ++a)
        for (int c = 0; c < nv; ++c) {
            double s = 0.0;
            for (int k = 0; k < 3; ++k) s += m[a][k] * p.jac[k * nv + c];
            jp[a * nv + c] = s;
        }
    return 2;
}

// In-place lower Cholesky factorization of an n x n SPD matrix (row-major). Returns
// false if a non-positive pivot is encountered.
bool cholesky_factor(double* a, int n) {
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j <= i; ++j) {
            double s = a[i * n + j];
            for (int k = 0; k < j; ++k) s -= a[i * n + k] * a[j * n + k];
            if (i == j) {
                if (s <= 0.0) return false;
                a[i * n + j] = std::sqrt(s);
            } else {
                a[i * n + j] = s / a[j * n + j];
            }
        }
        for (int j = i + 1; j < n; ++j) a[i * n + j] = 0.0; // keep upper zero
    }
    return true;
}

// Solve L L^T x = b given the lower factor produced by cholesky_factor.
void cholesky_solve(const double* l, int n, const double* b, double* x) {
    std::vector<double> y(n);
    for (int i = 0; i < n; ++i) {
        double s = b[i];
        for (int k = 0; k < i; ++k) s -= l[i * n + k] * y[k];
        y[i] = s / l[i * n + i];
    }
    for (int i = n - 1; i >= 0; --i) {
        double s = y[i];
        for (int k = i + 1; k < n; ++k) s -= l[k * n + i] * x[k];
        x[i] = s / l[i * n + i];
    }
}

} // namespace

bool project_pinhole(const FitCamera& cam, const double world_pos[3], double out_uv[2],
                     double* out_z) {
    double xc[3];
    for (int i = 0; i < 3; ++i) {
        xc[i] = cam.t_cw[i];
        for (int k = 0; k < 3; ++k) xc[i] += cam.R_cw[i * 3 + k] * world_pos[k];
    }
    if (out_z) *out_z = xc[2];
    if (xc[2] <= kDepthEps) {
        out_uv[0] = out_uv[1] = 0.0;
        return false;
    }
    out_uv[0] = cam.fx * xc[0] / xc[2] + cam.cx;
    out_uv[1] = cam.fy * xc[1] / xc[2] + cam.cy;
    return true;
}

double fit_residual_rms(const FitPoint* points, int n, FitSpace space, const FitCamera* cam) {
    double wsum = 0.0;   // sum of weight * rows
    double wsq = 0.0;    // sum of weight * ||r||^2
    for (int i = 0; i < n; ++i) {
        const FitPoint& p = points[i];
        if (p.confidence <= 0.0) continue;
        if (space == FitSpace::kWorld3D) {
            double e2 = 0.0;
            for (int a = 0; a < 3; ++a) {
                const double d = p.obs[a] - p.world_pos[a];
                e2 += d * d;
            }
            wsq += p.confidence * e2;
            wsum += p.confidence * 3.0;
        } else {
            double uv[2];
            double z = 0.0;
            if (!cam || !project_pinhole(*cam, p.world_pos, uv, &z) || z <= kDepthEps) continue;
            const double du = p.obs[0] - uv[0];
            const double dv = p.obs[1] - uv[1];
            wsq += p.confidence * (du * du + dv * dv);
            wsum += p.confidence * 2.0;
        }
    }
    return wsum > 0.0 ? std::sqrt(wsq / wsum) : 0.0;
}

FitStepResult fit_gauss_newton_step(const FitPoint* points, int n, int nv, FitSpace space,
                                    const FitCamera* cam, double damping, double* dq) {
    FitStepResult res;
    for (int c = 0; c < nv; ++c) dq[c] = 0.0;
    if (nv <= 0) return res;

    res.residual_rms = fit_residual_rms(points, n, space, cam);

    // Normal equations A = sum c_p Jp^T Jp (nv x nv), g = sum c_p Jp^T r_p (nv).
    std::vector<double> A(static_cast<size_t>(nv) * nv, 0.0);
    std::vector<double> g(nv, 0.0);
    const int max_rows = rows_for_space(space);
    std::vector<double> jp(static_cast<size_t>(max_rows) * nv);
    double r[3];

    for (int i = 0; i < n; ++i) {
        const FitPoint& p = points[i];
        if (p.confidence <= 0.0) continue;
        const int rows = build_point(p, nv, space, cam, r, jp.data());
        if (rows == 0) continue;
        res.rows += rows;
        const double w = p.confidence;
        for (int a = 0; a < rows; ++a) {
            const double* ja = jp.data() + static_cast<size_t>(a) * nv;
            const double wr = w * r[a];
            for (int c = 0; c < nv; ++c) {
                g[c] += ja[c] * wr;
                const double wj = w * ja[c];
                double* arow = A.data() + static_cast<size_t>(c) * nv;
                for (int d = c; d < nv; ++d) arow[d] += wj * ja[d];
            }
        }
    }
    if (res.rows == 0) return res;

    // Mirror the upper triangle into the lower one.
    for (int c = 0; c < nv; ++c)
        for (int d = c + 1; d < nv; ++d) A[static_cast<size_t>(d) * nv + c] = A[static_cast<size_t>(c) * nv + d];

    // Marquardt damping relative to the mean diagonal, with an absolute floor so a
    // degenerate (all-zero) normal matrix still factors instead of failing.
    double diag_mean = 0.0;
    for (int c = 0; c < nv; ++c) diag_mean += A[static_cast<size_t>(c) * nv + c];
    diag_mean = nv > 0 ? diag_mean / nv : 0.0;
    const double lambda = damping * diag_mean + 1e-12;
    for (int c = 0; c < nv; ++c) A[static_cast<size_t>(c) * nv + c] += lambda;

    if (!cholesky_factor(A.data(), nv)) return res; // ok stays false; dq stays zero
    cholesky_solve(A.data(), nv, g.data(), dq);
    res.ok = true;
    return res;
}

} // namespace biomech::inverse
