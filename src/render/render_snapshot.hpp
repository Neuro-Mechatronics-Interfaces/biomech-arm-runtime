// render_snapshot.hpp -- an owned, minimal copy of the simulation state that the
// render thread needs to reconstruct a pose and its overlays. It deliberately
// does NOT carry the full state frame (e.g. all 507 myoArm site poses, 3549
// doubles): the render thread reconstructs Cartesian site/geom positions itself
// by loading qpos/qvel into a visualization-only mjData and calling mj_forward.
// Only qpos, qvel, and the scalars needed for overlays/muscle coloring are
// copied, which keeps the simulation->render hand-off small and cheap.
//
// The simulation thread fills one of these from a polled BioStateFrame (copying
// out of the borrowed pointers immediately) and publishes it into a latest-value
// Mailbox<RenderSnapshot>; the render thread consumes the newest available and
// interpolates between the two most recent (see interpolate.hpp). No renderer or
// MuJoCo type appears here, so this struct crosses no ABI and is testable alone.
#ifndef BIOMECH_RENDER_RENDER_SNAPSHOT_HPP
#define BIOMECH_RENDER_RENDER_SNAPSHOT_HPP

#include <cstdint>
#include <vector>

namespace biomech::render {

struct RenderSnapshot {
    bool valid = false;         // false until the first real snapshot is copied
    uint32_t state_flags = 0;   // BioStateFlags passthrough

    // Timing (all nanoseconds unless noted).
    double sim_time_s = 0.0;
    int64_t sim_time_ns = 0;
    int64_t produced_wall_ns = 0; // when the sim produced this (runtime clock)
    int64_t input_source_time_ns = 0;
    int64_t input_age_ns = 0;

    // Provenance / counters for overlays.
    uint64_t frame_index = 0;
    uint64_t applied_sequence = 0;
    uint64_t dropped_input_count = 0;
    uint64_t output_overrun_count = 0;
    uint64_t deadline_miss_count = 0;
    uint64_t numerical_warning_count = 0;

    // Pose + overlay source arrays. Sized once (allocate) and memcpy'd per frame.
    std::vector<double> qpos;           // nq: reconstruct the full pose
    std::vector<double> qvel;           // nv: quaternion-correct interpolation & tips
    std::vector<float> ctrl;            // nu: commanded excitation (muscle color)
    std::vector<double> act;            // na: internal activation (muscle color)
    std::vector<double> actuator_force; // nu: actuator force (muscle color)

    void allocate(int nq, int nv, int nu, int na) {
        qpos.assign(nq, 0.0);
        qvel.assign(nv, 0.0);
        ctrl.assign(nu, 0.0f);
        act.assign(na, 0.0);
        actuator_force.assign(nu, 0.0);
    }
};

} // namespace biomech::render

#endif // BIOMECH_RENDER_RENDER_SNAPSHOT_HPP
