// interpolate.hpp -- visual interpolation of generalized coordinates between the
// two most recent simulation snapshots, for smooth rendering that is decoupled
// from the fixed physics cadence. Interpolated state is for DISPLAY ONLY and is
// never fed back into physics.
//
// Policy (see Part C of the milestone brief):
//   * Hinge/slide (scalar) coordinates interpolate linearly.
//   * Free-joint translation interpolates linearly; the free-joint rotation and
//     ball joints use normalized quaternion SLERP (shortest arc), never
//     component-wise linear interpolation.
//   * The interpolation fraction is clamped to [0,1]; when snapshots are stale
//     or out of order the routine reports "not active" and the caller renders the
//     newest complete snapshot rather than extrapolating.
//
// MuJoCo-free: operates on plain qpos arrays plus a JointLayout, so it is unit-
// tested in isolation.
#ifndef BIOMECH_RENDER_INTERPOLATE_HPP
#define BIOMECH_RENDER_INTERPOLATE_HPP

#include "render/joint_layout.hpp"

namespace biomech::render {

// The result of planning an interpolation between snapshot A (older) and B
// (newer) for a given render time.
struct InterpPlan {
    double fraction = 1.0; // 0 => render A, 1 => render B (clamped to [0,1])
    bool active = false;   // true if a genuine A->B interpolation applies
    bool clamped = false;  // true if the raw fraction fell outside [0,1]
};

// Plan interpolation for a render at time `t_render` between snapshots whose
// (monotonic) times are `t_a` <= `t_b`. Times may be sim time or wall time as
// long as they share a clock. `max_ahead` bounds how far past B we allow before
// giving up (defaults to no extrapolation: clamp at B).
//   * If t_b <= t_a (stale / non-increasing) => {1.0, active=false, clamped=true}
//     and the caller should render B (the newest complete snapshot).
//   * Otherwise fraction = (t_render - t_a) / (t_b - t_a), clamped to
//     [0, 1 + max_ahead] then to [0,1] for the returned fraction; `clamped` marks
//     that the raw value was outside [0,1].
inline InterpPlan plan_interpolation(double t_a, double t_b, double t_render,
                                     double max_ahead = 0.0) {
    InterpPlan p;
    const double span = t_b - t_a;
    if (!(span > 0.0)) {
        // Non-increasing or equal timestamps: cannot interpolate safely.
        p.fraction = 1.0;
        p.active = false;
        p.clamped = true;
        return p;
    }
    double raw = (t_render - t_a) / span;
    p.clamped = (raw < 0.0 || raw > 1.0);
    // Bound extrapolation, then present a fraction inside [0,1] for the blend.
    const double upper = 1.0 + (max_ahead > 0.0 ? max_ahead : 0.0);
    if (raw < 0.0) raw = 0.0;
    if (raw > upper) raw = upper;
    p.fraction = raw > 1.0 ? 1.0 : raw;
    p.active = true;
    return p;
}

// Normalized quaternion SLERP for MuJoCo (w,x,y,z) quaternions. Chooses the
// shortest arc (flips b if the dot product is negative) and falls back to
// normalized linear interpolation when the quaternions are nearly parallel
// (avoids division by a near-zero sin). Writes 4 components to `out`.
void slerp_wxyz(const double* a, const double* b, double t, double* out);

// Interpolate a full qpos vector from `a` to `b` at fraction `t` (expected in
// [0,1]) using the joint layout to decide linear vs spherical per joint. `out`
// must have room for layout.nq doubles. `a`, `b`, and `out` may not alias.
void interpolate_qpos(const JointLayout& layout, const double* a, const double* b, double t,
                      double* out);

} // namespace biomech::render

#endif // BIOMECH_RENDER_INTERPOLATE_HPP
