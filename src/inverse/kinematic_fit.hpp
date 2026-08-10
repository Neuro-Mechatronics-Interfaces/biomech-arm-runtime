// kinematic_fit.hpp -- pure, MuJoCo-free least-squares kernel behind the external
// kinematic fit (ABI minor 7, bio_fit_observations).
//
// The runtime half of the fit is unavoidably MuJoCo-coupled: it places the model
// on a scratch mjData, calls mj_forward, and reads each named site/body world
// position and its 3xnv position Jacobian (mj_jacSite / mj_jac). Everything that
// is NOT MuJoCo -- turning those positions/Jacobians plus the observations into a
// residual, projecting a world point through a pinhole camera for IMAGE_2D, and
// assembling and solving ONE damped Gauss-Newton normal-equation step for the
// generalized-velocity increment dq -- lives here, so it is a self-contained,
// deterministic, allocation-light kernel with a standalone unit test (no MuJoCo),
// exactly like the static-optimization QP behind bio_inverse_activation.
//
// Objective. For each matched point p with confidence c_p we minimise the
// confidence-weighted reprojection/registration residual, linearised about the
// current posture:  minimise  sum_p c_p || r_p - J_p dq ||^2 , where
//   * WORLD_3D: r_p = obs_p - world_pos_p        (3 rows), J_p = world Jacobian.
//   * IMAGE_2D: r_p = obs_uv_p - project(world_pos_p) (2 rows), J_p = the pinhole
//     projection Jacobian d(u,v)/dq = dproj/dXc . R(world->cam) . world Jacobian.
// The normal equations (sum_p c_p J_p^T J_p + lambda I) dq = sum_p c_p J_p^T r_p
// are solved by a small dense Cholesky; the caller integrates qpos by +dq
// (mj_integratePos) and re-evaluates, iterating a bounded number of times.
#ifndef BIOMECH_INVERSE_KINEMATIC_FIT_HPP
#define BIOMECH_INVERSE_KINEMATIC_FIT_HPP

#include <cstdint>

namespace biomech::inverse {

// The observation space of a batch (mirrors BioObservationSpace, kept MuJoCo- and
// ABI-header-free so this kernel is independently testable).
enum class FitSpace { kImage2D = 0, kWorld3D = 1 };

// Pinhole camera for IMAGE_2D. R_cw is the row-major 3x3 world->camera rotation;
// t_cw the world->camera translation (metres). Projection uses the OpenCV pinhole
// convention: camera looks down +Z_cam, u = fx*Xc/Zc + cx, v = fy*Yc/Zc + cy,
// valid only when Zc > 0.
struct FitCamera {
    double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
    double R_cw[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    double t_cw[3] = {0, 0, 0};
};

// One matched point for the current posture. world_pos is the model site/body
// world position; jac is its 3 x nv row-major position Jacobian (d world_pos /
// d qvel), owned by the caller. obs is the observation (u,v,_ for IMAGE_2D, x,y,z
// for WORLD_3D). confidence (> 0) weights the point.
struct FitPoint {
    double world_pos[3] = {0, 0, 0};
    const double* jac = nullptr; // 3 * nv, row-major
    double obs[3] = {0, 0, 0};
    double confidence = 1.0;
};

// Project a world point through the pinhole camera. Writes pixel (u,v) into out_uv
// and the camera-frame depth into *out_z. Returns true iff the point is in front
// of the camera (depth > eps) and thus has a valid projection.
bool project_pinhole(const FitCamera& cam, const double world_pos[3], double out_uv[2],
                     double* out_z);

// Confidence-weighted RMS residual across all matched points and coordinates, in
// the space's native units (pixels for IMAGE_2D, metres for WORLD_3D). Points
// behind an IMAGE_2D camera contribute no rows. Returns 0 when no rows are usable.
double fit_residual_rms(const FitPoint* points, int n, FitSpace space, const FitCamera* cam);

struct FitStepResult {
    bool ok = false;         // linear solve succeeded (SPD normal matrix)
    int rows = 0;            // residual rows contributed this step
    double residual_rms = 0; // weighted RMS BEFORE this step (== fit_residual_rms)
};

// Assemble and solve one damped Gauss-Newton step. `damping` is a relative
// Marquardt factor: the diagonal of the normal matrix is inflated by
// damping * mean(diag) + tiny, keeping the solve well-posed for redundant or
// rank-deficient point sets. dq (length nv) receives the generalized-velocity
// increment; it is zeroed if no rows are usable or the solve fails. nv columns of
// each FitPoint.jac are read.
FitStepResult fit_gauss_newton_step(const FitPoint* points, int n, int nv, FitSpace space,
                                    const FitCamera* cam, double damping, double* dq);

} // namespace biomech::inverse

#endif // BIOMECH_INVERSE_KINEMATIC_FIT_HPP
