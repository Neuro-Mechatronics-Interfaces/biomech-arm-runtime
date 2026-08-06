#include "afferent/spindle.hpp"

#include <cmath>

namespace biomech::afferent {

double velocity_term(const SpindleParams& p, double velocity) {
    if (p.rectify_velocity) {
        // Stretch-only: shortening contributes nothing to the primary velocity
        // response (the paper's rectified power law).
        const double v = velocity > 0.0 ? velocity : 0.0;
        return p.k_v * std::pow(v, p.p_v);
    }
    // Signed power law for callers that want a symmetric response; std::pow of a
    // negative base with a fractional exponent is NaN, so operate on |v| and
    // restore the sign.
    const double mag = std::pow(std::fabs(velocity), p.p_v);
    return p.k_v * std::copysign(mag, velocity);
}

double ia_rate(const SpindleParams& p, const SpindleInput& in, FusimotorMode mode) {
    if (mode == FusimotorMode::kDisabled) return std::nan("");

    const double vel = velocity_term(p, in.velocity);
    const double len = p.k_l * (in.length - p.l_ref);

    // Fusimotor (gamma) contribution. Static bias is scaled by the [0,1] gamma
    // level; the linked mode adds an alpha/EMG-driven dynamic component.
    double gamma = in.fusimotor;
    if (gamma < 0.0) gamma = 0.0;
    if (gamma > 1.0) gamma = 1.0;
    double drive = p.bias * gamma;
    if (mode == FusimotorMode::kLinkedEmg) {
        const double emg = in.emg > 0.0 ? in.emg : 0.0;
        drive += p.k_emg * emg;
    }

    double rate = vel + len + drive;
    if (rate < 0.0) rate = 0.0;                 // spindle falls silent, never negative
    if (rate > p.rate_max) rate = p.rate_max;   // saturation
    return rate;
}

} // namespace biomech::afferent
