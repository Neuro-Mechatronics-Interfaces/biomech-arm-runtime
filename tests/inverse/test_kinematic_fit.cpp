// test_kinematic_fit -- standalone (no MuJoCo) checks of the pure kinematic-fit
// kernel behind bio_fit_observations: pinhole projection, confidence-weighted RMS,
// and a single damped Gauss-Newton step for both WORLD_3D and IMAGE_2D. The
// MuJoCo half (mj_jacSite / mj_jac assembly, joint-limit projection) needs a real
// model and is covered by the full C-ABI test; this kernel is the behaviour-
// verifiable half, tested here in the MuJoCo-free CI gate like the static-opt QP.
#include "inverse/kinematic_fit.hpp"

#include <cmath>
#include <cstdio>

using namespace biomech::inverse;

namespace {
int g_fail = 0;
void check(bool c, const char* m) {
    if (!c) { std::fprintf(stderr, "FAIL: %s\n", m); ++g_fail; }
}
bool close(double a, double b, double tol) { return std::fabs(a - b) <= tol; }
} // namespace

int main() {
    // --- project_pinhole -------------------------------------------------------
    {
        FitCamera cam;
        cam.fx = 100; cam.fy = 100; cam.cx = 50; cam.cy = 50; // R = I, t = 0 (defaults)
        double uv[2], z = 0;
        const double on_axis[3] = {0, 0, 2};
        const double off_axis[3] = {0.1, 0, 2};
        const double behind[3] = {0, 0, -1};
        check(project_pinhole(cam, on_axis, uv, &z), "on-axis point projects");
        check(close(uv[0], 50, 1e-9) && close(uv[1], 50, 1e-9), "on-axis -> principal point");
        check(close(z, 2, 1e-9), "depth reported");
        project_pinhole(cam, off_axis, uv, &z);
        check(close(uv[0], 55, 1e-9) && close(uv[1], 50, 1e-9), "off-axis pixel");
        check(!project_pinhole(cam, behind, uv, &z), "behind camera rejected");
    }

    // --- WORLD_3D residual + one GN step recovers the offset -------------------
    {
        const double jac[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1}; // dworld/dq = I (nv = 3)
        FitPoint p;
        p.world_pos[0] = p.world_pos[1] = p.world_pos[2] = 0.0;
        p.jac = jac;
        p.obs[0] = 0.1; p.obs[1] = -0.2; p.obs[2] = 0.3;
        p.confidence = 1.0;
        const double rms = fit_residual_rms(&p, 1, FitSpace::kWorld3D, nullptr);
        check(close(rms, std::sqrt((0.01 + 0.04 + 0.09) / 3.0), 1e-9), "world RMS");
        double dq[3] = {0, 0, 0};
        FitStepResult r = fit_gauss_newton_step(&p, 1, 3, FitSpace::kWorld3D, nullptr, 0.0, dq);
        check(r.ok && r.rows == 3, "world GN step ok");
        check(close(dq[0], 0.1, 1e-6) && close(dq[1], -0.2, 1e-6) && close(dq[2], 0.3, 1e-6),
              "world GN recovers the offset (J = I)");
    }

    // --- IMAGE_2D one GN step reduces reprojection error ----------------------
    {
        FitCamera cam;
        cam.fx = 100; cam.fy = 100; cam.cx = 50; cam.cy = 50;
        const double jac[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
        FitPoint p;
        p.world_pos[0] = 0.0; p.world_pos[1] = 0.0; p.world_pos[2] = 2.0;
        p.jac = jac;
        // obs = projection of a world point offset by +0.02 in x: u = 100*0.02/2+50 = 51.
        p.obs[0] = 51.0; p.obs[1] = 50.0; p.obs[2] = 0.0;
        p.confidence = 1.0;
        const double rms0 = fit_residual_rms(&p, 1, FitSpace::kImage2D, &cam);
        check(close(rms0, std::sqrt((1.0 + 0.0) / 2.0), 1e-9), "image RMS (1 px in u)");
        double dq[3] = {0, 0, 0};
        FitStepResult r = fit_gauss_newton_step(&p, 1, 3, FitSpace::kImage2D, &cam, 0.0, dq);
        check(r.ok && r.rows == 2, "image GN step ok");
        // Jp = diag(fx/z, fy/z) on (x,y); dq0 = r_u / (fx/z) = 1 / 50 = 0.02.
        check(close(dq[0], 0.02, 1e-6), "image GN recovers x offset");
        // Apply the step to the world point and confirm the residual drops to ~0.
        FitPoint moved = p;
        moved.world_pos[0] += dq[0];
        moved.world_pos[1] += dq[1];
        moved.world_pos[2] += dq[2];
        const double rms1 = fit_residual_rms(&moved, 1, FitSpace::kImage2D, &cam);
        check(rms1 < 1e-6, "image GN step drives residual to zero");
    }

    // --- confidence <= 0 contributes no rows ----------------------------------
    {
        const double jac[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
        FitPoint p;
        p.world_pos[0] = p.world_pos[1] = p.world_pos[2] = 0.0;
        p.jac = jac;
        p.obs[0] = 1.0; p.obs[1] = 1.0; p.obs[2] = 1.0;
        p.confidence = 0.0;
        double dq[3] = {9, 9, 9};
        FitStepResult r = fit_gauss_newton_step(&p, 1, 3, FitSpace::kWorld3D, nullptr, 0.0, dq);
        check(r.rows == 0 && !r.ok, "zero-confidence point yields no rows");
        check(dq[0] == 0.0 && dq[1] == 0.0 && dq[2] == 0.0, "dq zeroed when no rows");
    }

    if (g_fail == 0) { std::printf("OK: kinematic_fit kernel\n"); return 0; }
    std::fprintf(stderr, "%d failure(s)\n", g_fail);
    return 1;
}
