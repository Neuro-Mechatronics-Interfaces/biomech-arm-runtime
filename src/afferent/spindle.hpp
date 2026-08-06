// spindle.hpp -- muscle-spindle (group Ia) afferent firing-rate model.
//
// A pure, MuJoCo-free implementation of the ensemble spindle-primary firing
// model of Prochazka & Gorassini, "Models of ensemble firing of muscle spindle
// afferents recorded during normal locomotion in cats", J. Physiol. 507.1
// (1998), pp. 277-291 (see refs/). The runtime supplies fascicle length and
// velocity per muscle; this module maps them to an estimated Ia firing rate.
//
// Model (their "hybrid" Model F, Fig. 3F / Fig. 7), generalized per muscle:
//
//     Ia = gain * ( k_v * rect(v)^p_v  +  k_l * (L - L_ref) )  +  drive
//
//   * The velocity term is a POWER LAW with exponent ~0.5-0.6 -- firing is
//     approximately proportional to the square root of stretch velocity. This
//     dominates the fit during fast movements (their Model E, r^2 = 0.94).
//   * The length term (k_l) is what makes the model "more generally valid at
//     low muscle velocities (see Fig. 7)" -- i.e. exactly the resting / slowly
//     drooping regime, where the velocity term vanishes and firing is carried
//     by length and fusimotor bias.
//   * `drive` is the fusimotor (gamma) contribution. The paper's constant 82
//     imp/s offset for hamstring is static fusimotor bias; the small EMG-linked
//     term (Fig. 2, "+15*EMG") mimics alpha-linked dynamic fusimotor action.
//     Because firing depends on fusimotor state, the afferent estimate is GATED
//     on a fusimotor mode being selected (see FusimotorMode::kDisabled).
//
// Units are per-muscle and defined by the caller's SpindleParams: pick length in
// mm and velocity in mm/s to reproduce the paper's coefficients directly, or in
// normalized fascicle length (L/L0) and L0/s with rescaled gains. The module is
// unit-agnostic; only internal consistency between params and inputs matters.
#ifndef BIOMECH_AFFERENT_SPINDLE_HPP
#define BIOMECH_AFFERENT_SPINDLE_HPP

namespace biomech::afferent {

// How the fusimotor (gamma) contribution is supplied. The afferent estimate is
// physiologically meaningless without a fusimotor state, so kDisabled is a first-
// class "not enabled yet" value: ia_rate() returns a quiet NaN for it and the
// integration layer reports the channel as unavailable.
enum class FusimotorMode {
    kDisabled = 0,   // no estimate produced (efferent/fusimotor not provided)
    kStaticBias = 1, // static fusimotor bias only (the paper's constant offset)
    kLinkedEmg = 2,  // static bias + alpha/EMG-linked dynamic fusimotor term
};

inline bool ia_enabled(FusimotorMode mode) { return mode != FusimotorMode::kDisabled; }

// Per-muscle spindle coefficients. Defaults reproduce the hamstring fit of
// Prochazka & Gorassini Model F (Ia = 4.3*v^0.6 + 2*(L-L_ref) + 82) when length
// is in mm and velocity in mm/s.
struct SpindleParams {
    double k_v = 4.3;              // velocity-term gain
    double p_v = 0.6;              // velocity exponent (paper: 0.5-0.6)
    double k_l = 2.0;              // length-term gain (Model F length component)
    double bias = 82.0;           // full static fusimotor bias (imp/s at gamma=1)
    double k_emg = 15.0;          // alpha/EMG-linked fusimotor gain (Fig. 2)
    double l_ref = 0.0;           // reference (resting) length; subtracted from L
    double rate_max = 1000.0;     // saturation cap (imp/s)
    bool rectify_velocity = true; // stretch-only power law (shortening -> no vel term)
};

// Per-frame drive for one muscle's spindle.
struct SpindleInput {
    double length = 0.0;    // fascicle length (same units/frame as params)
    double velocity = 0.0;  // fascicle velocity (length units per second)
    double fusimotor = 1.0; // static gamma drive in [0,1], scales `bias`
    double emg = 0.0;       // dynamic alpha/EMG drive (>=0), used by kLinkedEmg
};

// Estimated group-Ia firing rate in impulses/s. Returns NaN when
// mode == kDisabled. The result is clamped to [0, rate_max]: spindles fall
// silent (rate 0) during rapid shortening or without fusimotor drive rather than
// producing a negative rate.
double ia_rate(const SpindleParams& params, const SpindleInput& in, FusimotorMode mode);

// The velocity term in isolation (k_v * rect(v)^p_v), exposed for testing and
// for callers that want to inspect the length/velocity split. Applies the same
// rectification / signed-power convention as ia_rate.
double velocity_term(const SpindleParams& params, double velocity);

} // namespace biomech::afferent

#endif // BIOMECH_AFFERENT_SPINDLE_HPP
