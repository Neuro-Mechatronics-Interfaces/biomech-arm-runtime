// state_snapshot.hpp -- internal, versioned physics-state snapshot.
//
// This is the C++ value that lives in the triple-buffer mailbox. bio_poll_state
// copies scalars from it and points the public BioStateFrame's array members at
// its vectors' storage (valid until the next poll). It never exposes MuJoCo
// structs, so downstream code is decoupled from mjModel/mjData layout.
#ifndef BIOMECH_STATE_STATE_SNAPSHOT_HPP
#define BIOMECH_STATE_STATE_SNAPSHOT_HPP

#include <cstdint>
#include <vector>

namespace biomech::state {

struct Counters {
    uint64_t frame_index = 0;
    uint64_t dropped_input = 0;
    uint64_t output_overrun = 0;
    uint64_t deadline_miss = 0;
    uint64_t numerical_warning = 0;
};

// Fixed per-model dimensions, resolved once at load. Used to size the vectors.
struct Dims {
    uint32_t nq = 0;      // qpos
    uint32_t nv = 0;      // qvel / qacc
    uint32_t nu = 0;      // actuators (ctrl, actuator_force)
    uint32_t na = 0;      // actuator activation state (act)
    uint32_t ntendon = 0; // ten_length / ten_velocity
    uint32_t nsite = 0;   // selected sites for pose/vel/contact
    uint32_t nsensordata = 0;
    uint32_t nspindle = 0; // muscle-spindle afferent channels (<= nu)
    uint32_t nbody = 0;    // MuJoCo bodies (body_pose, 7 each; body 0 == world)
    bool emit_qacc = false;
};

struct StateSnapshot {
    uint32_t flags = 0; // BioStateFlags

    uint64_t applied_sequence = 0;
    int64_t input_source_time_ns = 0;
    int64_t applied_wall_ns = 0;
    int64_t sim_time_ns = 0;
    double sim_time_s = 0.0;
    int64_t produced_wall_ns = 0;
    int64_t input_age_ns = 0;

    Counters counters;

    std::vector<double> qpos;
    std::vector<double> qvel;
    std::vector<double> qacc;
    std::vector<float> ctrl;
    std::vector<double> act;
    std::vector<double> actuator_force;
    std::vector<double> qfrc_actuator;
    std::vector<double> ten_length;
    std::vector<double> ten_velocity;
    std::vector<double> site_pose;     // 7 * nsite (px,py,pz, qw,qx,qy,qz)
    std::vector<double> site_vel;      // 6 * nsite (vx,vy,vz, wx,wy,wz)
    std::vector<double> contact_force; // 3 * nsite (fx,fy,fz), world frame
    std::vector<double> sensordata;
    std::vector<double> afferent_ia;   // nspindle group-Ia rates (imp/s), NaN if off
    std::vector<double> body_pose;     // 7 * nbody (px,py,pz, qw,qx,qy,qz), world

    void allocate(const Dims& d) {
        qpos.assign(d.nq, 0.0);
        qvel.assign(d.nv, 0.0);
        qacc.assign(d.emit_qacc ? d.nv : 0, 0.0);
        ctrl.assign(d.nu, 0.0f);
        act.assign(d.na, 0.0);
        actuator_force.assign(d.nu, 0.0);
        qfrc_actuator.assign(d.nv, 0.0);
        ten_length.assign(d.ntendon, 0.0);
        ten_velocity.assign(d.ntendon, 0.0);
        site_pose.assign(7u * d.nsite, 0.0);
        site_vel.assign(6u * d.nsite, 0.0);
        contact_force.assign(3u * d.nsite, 0.0);
        sensordata.assign(d.nsensordata, 0.0);
        afferent_ia.assign(d.nspindle, 0.0);
        body_pose.assign(7u * d.nbody, 0.0);
    }
};

} // namespace biomech::state

#endif // BIOMECH_STATE_STATE_SNAPSHOT_HPP
