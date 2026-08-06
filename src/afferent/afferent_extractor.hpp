// afferent_extractor.hpp -- post-step afferent (group-Ia) extraction.
//
// Bridges the MuJoCo simulation state to the pure-math spindle model: for each
// resolved SpindleMuscle it reads mjData.actuator_length / actuator_velocity
// (the fibre-ish drive, NOT tendon length), combines them with the per-muscle
// fusimotor (gamma) and alpha/EMG drive, and calls biomech::afferent::ia_rate.
//
// This is a POST-STEP read, mirroring the site/contact extraction: it is called
// after mj_step, never inside the substep loop, so it stays off the hot path.
#ifndef BIOMECH_AFFERENT_AFFERENT_EXTRACTOR_HPP
#define BIOMECH_AFFERENT_AFFERENT_EXTRACTOR_HPP

#include <vector>

#include "afferent/spindle.hpp"

struct mjData_;
typedef struct mjData_ mjData;

namespace biomech::sim {
struct SpindleMuscle;
}

namespace biomech::afferent {

// Fill `out_ia` (resized to muscles.size()) with the per-muscle Ia firing rate.
//   * `mode` gates the whole block: kDisabled -> every entry is NaN.
//   * `gamma` is the per-muscle static fusimotor level in [0,1]; if empty, 1.0
//     is used for every muscle.
//   * `emg` is the per-muscle alpha/EMG-linked drive (>= 0), used only by
//     kLinkedEmg; if empty, 0.0 is used.
// gamma/emg, when non-empty, must be indexed 1:1 with `muscles`.
void extract_ia(const mjData* d, const std::vector<sim::SpindleMuscle>& muscles,
                FusimotorMode mode, const std::vector<double>& gamma,
                const std::vector<double>& emg, std::vector<double>& out_ia);

} // namespace biomech::afferent

#endif // BIOMECH_AFFERENT_AFFERENT_EXTRACTOR_HPP
