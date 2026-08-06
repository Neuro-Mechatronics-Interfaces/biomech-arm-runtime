#include "render/interpolate.hpp"

#include <cmath>

namespace biomech::render {

void slerp_wxyz(const double* a, const double* b, double t, double* out) {
    // Dot product (cosine of half-angle between orientations).
    double dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];

    // Shortest arc: if the dot is negative, negate b so we interpolate the short
    // way around (q and -q represent the same rotation).
    double bb[4] = {b[0], b[1], b[2], b[3]};
    if (dot < 0.0) {
        dot = -dot;
        bb[0] = -bb[0];
        bb[1] = -bb[1];
        bb[2] = -bb[2];
        bb[3] = -bb[3];
    }

    double c0, c1;
    if (dot > 0.9995) {
        // Nearly parallel: linear blend then renormalize (nlerp) avoids the
        // sin(theta) ~ 0 blow-up in the slerp formula.
        c0 = 1.0 - t;
        c1 = t;
    } else {
        const double theta = std::acos(dot);
        const double sin_theta = std::sin(theta);
        c0 = std::sin((1.0 - t) * theta) / sin_theta;
        c1 = std::sin(t * theta) / sin_theta;
    }

    double q[4];
    for (int i = 0; i < 4; ++i) q[i] = c0 * a[i] + c1 * bb[i];
    const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (n > 0.0) {
        for (int i = 0; i < 4; ++i) out[i] = q[i] / n;
    } else {
        // Degenerate (both inputs zero); emit identity.
        out[0] = 1.0;
        out[1] = out[2] = out[3] = 0.0;
    }
}

void interpolate_qpos(const JointLayout& layout, const double* a, const double* b, double t,
                      double* out) {
    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;
    for (const JointSpan& j : layout.joints) {
        const int q = j.qpos_adr;
        switch (j.type) {
            case JointType::Hinge:
            case JointType::Slide:
                out[q] = a[q] + (b[q] - a[q]) * t;
                break;
            case JointType::Ball:
                slerp_wxyz(&a[q], &b[q], t, &out[q]);
                break;
            case JointType::Free:
                // Translation (linear).
                out[q + 0] = a[q + 0] + (b[q + 0] - a[q + 0]) * t;
                out[q + 1] = a[q + 1] + (b[q + 1] - a[q + 1]) * t;
                out[q + 2] = a[q + 2] + (b[q + 2] - a[q + 2]) * t;
                // Rotation (spherical) on the (w,x,y,z) block at q+3.
                slerp_wxyz(&a[q + 3], &b[q + 3], t, &out[q + 3]);
                break;
        }
    }
}

} // namespace biomech::render
