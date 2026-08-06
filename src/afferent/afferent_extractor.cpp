#include "afferent/afferent_extractor.hpp"

#include <mujoco/mujoco.h>

#include "simulation/model.hpp"

namespace biomech::afferent {

void extract_ia(const mjData* d, const std::vector<sim::SpindleMuscle>& muscles,
                FusimotorMode mode, const std::vector<double>& gamma,
                const std::vector<double>& emg, std::vector<double>& out_ia) {
    out_ia.assign(muscles.size(), 0.0);
    for (size_t k = 0; k < muscles.size(); ++k) {
        const sim::SpindleMuscle& sm = muscles[k];
        const int id = sm.actuator_id;

        SpindleInput in;
        // actuator_length/velocity are the fibre-ish drive; scale SI (m, m/s)
        // into the params' units (mm, mm/s by default).
        in.length = d->actuator_length[id] * sm.length_scale;
        in.velocity = d->actuator_velocity[id] * sm.length_scale;
        in.fusimotor = gamma.empty() ? 1.0 : gamma[k];
        in.emg = emg.empty() ? 0.0 : emg[k];

        out_ia[k] = ia_rate(sm.params, in, mode);
    }
}

} // namespace biomech::afferent
