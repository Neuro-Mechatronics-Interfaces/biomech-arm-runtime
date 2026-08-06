#include "runtime/model_manifest.hpp"

#include <mujoco/mujoco.h>

#include <sstream>
#include <string>

#include "simulation/substep_scheduler.hpp"

namespace biomech::runtime {
namespace {

std::string esc(const std::string& s) {
    std::string o;
    o.reserve(s.size() + 2);
    for (char c : s) {
        switch (c) {
            case '"': o += "\\\""; break;
            case '\\': o += "\\\\"; break;
            case '\n': o += "\\n"; break;
            case '\r': o += "\\r"; break;
            case '\t': o += "\\t"; break;
            default: o += c; break;
        }
    }
    return o;
}

std::string name_or(const mjModel* m, int objtype, int id, const char* prefix) {
    const char* nm = mj_id2name(m, objtype, id);
    if (nm) return nm;
    return std::string(prefix) + std::to_string(id);
}

void field(std::ostringstream& j, bool& first, const char* name, long count, const char* units,
           const char* frame, const char* note) {
    if (!first) j << ",";
    first = false;
    j << "\n    {\"name\":\"" << name << "\",\"count\":" << count << ",\"units\":\"" << units
      << "\",\"reference_frame\":\"" << frame << "\",\"notes\":\"" << note << "\"}";
}

} // namespace

std::string build_model_manifest_json(const mjModel* m, const ModelManifestOptions& opt) {
    const double timestep = m->opt.timestep;
    // Interval-driven substep policy (Phase 3G). If a legacy fixed substep count
    // is supplied it wins; otherwise derive from the activation interval so the
    // manifest reflects the real runtime cadence for this model's timestep.
    double interval = opt.frame_interval_s;
    uint32_t substeps;
    bool exact;
    if (opt.substeps_per_frame) {
        substeps = opt.substeps_per_frame;
        if (interval <= 0.0) interval = substeps * timestep;
        exact = true;
    } else {
        if (interval <= 0.0) interval = 0.010;
        const sim::SubstepScheduler sched(interval, timestep);
        substeps = sched.nominal_substeps();
        exact = sched.exact_ratio();
    }
    const std::string display =
        opt.model_display_name.empty() ? opt.model_id : opt.model_display_name;

    std::ostringstream j;
    j << "{\n";
    j << "  \"schema_version\": 2,\n";
    j << "  \"model_id\": \"" << esc(opt.model_id) << "\",\n";
    j << "  \"model_display_name\": \"" << esc(display) << "\",\n";
    j << "  \"model_hash\": \"" << esc(opt.model_hash) << "\",\n";
    j << "  \"mujoco_version\": \"" << mj_versionString() << "\",\n";
    j << "  \"physics_timestep_s\": " << timestep << ",\n";
    j << "  \"activation_interval_s\": " << interval << ",\n";
    j << "  \"substeps_per_frame\": " << substeps << ",\n";
    j << "  \"substeps_exact\": " << (exact ? "true" : "false") << ",\n";
    // Simulated time advanced per frame. For an exact ratio this equals the
    // activation interval; for a non-integer ratio it is the mean (the drift-free
    // accumulator alternates the per-frame step count around `substeps`).
    j << "  \"frame_period_s\": " << (substeps * timestep) << ",\n";

    // Counts.
    j << "  \"counts\": {"
      << "\"nq\":" << m->nq << ",\"nv\":" << m->nv << ",\"nu\":" << m->nu << ",\"na\":" << m->na
      << ",\"nbody\":" << m->nbody << ",\"njnt\":" << m->njnt << ",\"ntendon\":" << m->ntendon
      << ",\"nsensor\":" << m->nsensor << ",\"nsensordata\":" << m->nsensordata
      << ",\"ngeom\":" << m->ngeom << ",\"nsite\":" << m->nsite << ",\"nmesh\":" << m->nmesh
      << "},\n";

    // Activation channels: one per actuator, with muscle / activation-state
    // detection derived from MuJoCo actuator transmission types (never from
    // names). is_muscle is true when the gain or bias model is MUSCLE. The
    // activation-state index is actuator_actadr (-1 if the actuator is stateless);
    // nu != na in general.
    j << "  \"activation_channels\": [";
    {
        bool first = true;
        for (int i = 0; i < m->nu; ++i) {
            const bool limited = m->actuator_ctrllimited[i] != 0;
            const double lo = limited ? m->actuator_ctrlrange[2 * i + 0] : 0.0;
            const double hi = limited ? m->actuator_ctrlrange[2 * i + 1] : 1.0;
            const int gain = m->actuator_gaintype[i];
            const int bias = m->actuator_biastype[i];
            const int dyn = m->actuator_dyntype[i];
            const bool is_muscle = (gain == mjGAIN_MUSCLE) || (bias == mjBIAS_MUSCLE);
            const int actadr = m->actuator_actadr[i];
            const int actnum = m->actuator_actnum[i];
            if (!first) j << ",";
            first = false;
            j << "\n    {\"index\":" << i << ",\"name\":\""
              << esc(name_or(m, mjOBJ_ACTUATOR, i, "actuator_"))
              << "\",\"units\":\"normalized_excitation\""
              << ",\"minimum\":" << lo << ",\"maximum\":" << hi
              << ",\"ctrl_limited\":" << (limited ? "true" : "false")
              << ",\"is_muscle\":" << (is_muscle ? "true" : "false")
              << ",\"has_activation\":" << (actnum > 0 ? "true" : "false")
              << ",\"act_index\":" << actadr << ",\"act_num\":" << actnum
              << ",\"gaintype\":" << gain << ",\"biastype\":" << bias << ",\"dyntype\":" << dyn
              << "}";
        }
    }
    j << "\n  ],\n";

    // Joints: type/address/limits for index-to-joint mapping of qpos/qvel.
    j << "  \"joints\": [";
    {
        bool first = true;
        for (int i = 0; i < m->njnt; ++i) {
            if (!first) j << ",";
            first = false;
            j << "\n    {\"index\":" << i << ",\"name\":\""
              << esc(name_or(m, mjOBJ_JOINT, i, "joint_")) << "\",\"type\":" << m->jnt_type[i]
              << ",\"qposadr\":" << m->jnt_qposadr[i] << ",\"dofadr\":" << m->jnt_dofadr[i]
              << ",\"limited\":" << (m->jnt_limited[i] ? "true" : "false") << ",\"range\":["
              << m->jnt_range[2 * i + 0] << "," << m->jnt_range[2 * i + 1] << "]}";
        }
    }
    j << "\n  ],\n";

    // Tendons.
    j << "  \"tendons\": [";
    {
        bool first = true;
        for (int i = 0; i < m->ntendon; ++i) {
            if (!first) j << ",";
            first = false;
            j << "\n    {\"index\":" << i << ",\"name\":\""
              << esc(name_or(m, mjOBJ_TENDON, i, "tendon_")) << "\",\"limited\":"
              << (m->tendon_limited[i] ? "true" : "false") << ",\"range\":["
              << m->tendon_range[2 * i + 0] << "," << m->tendon_range[2 * i + 1] << "]}";
        }
    }
    j << "\n  ],\n";

    // Sensors: type/dim/address for interpreting sensordata.
    j << "  \"sensors\": [";
    {
        bool first = true;
        for (int i = 0; i < m->nsensor; ++i) {
            if (!first) j << ",";
            first = false;
            j << "\n    {\"index\":" << i << ",\"name\":\""
              << esc(name_or(m, mjOBJ_SENSOR, i, "sensor_")) << "\",\"type\":" << m->sensor_type[i]
              << ",\"dim\":" << m->sensor_dim[i] << ",\"adr\":" << m->sensor_adr[i] << "}";
        }
    }
    j << "\n  ],\n";

    // Sites (Cartesian outputs: palm/wrist/fingertips are a subset).
    j << "  \"sites\": [";
    {
        bool first = true;
        for (int i = 0; i < m->nsite; ++i) {
            if (!first) j << ",";
            first = false;
            j << "\n    {\"index\":" << i << ",\"name\":\""
              << esc(name_or(m, mjOBJ_SITE, i, "site_")) << "\",\"body\":" << m->site_bodyid[i]
              << "}";
        }
    }
    j << "\n  ],\n";

    // Bodies: index/name/parent for resolving output-profile body references
    // (e.g. a curated profile's hand-root body) to ids at runtime, and for the
    // viewer's camera-tracking targets. No per-frame use; resolved once at init.
    j << "  \"bodies\": [";
    {
        bool first = true;
        for (int i = 0; i < m->nbody; ++i) {
            if (!first) j << ",";
            first = false;
            j << "\n    {\"index\":" << i << ",\"name\":\""
              << esc(name_or(m, mjOBJ_BODY, i, "body_")) << "\",\"parent\":" << m->body_parentid[i]
              << "}";
        }
    }
    j << "\n  ],\n";

    // State-field dictionary (see docs/state_fields.md).
    j << "  \"state_fields\": [";
    {
        bool first = true;
        field(j, first, "qpos", m->nq, "model_dependent", "generalized",
              "generalized positions, MuJoCo joint order");
        field(j, first, "qvel", m->nv, "model_dependent", "generalized", "generalized velocities");
        field(j, first, "qacc", opt.emit_qacc ? m->nv : 0, "model_dependent", "generalized",
              "generalized accelerations (if enabled)");
        field(j, first, "ctrl", m->nu, "normalized_excitation", "actuator",
              "last applied excitation, channel order");
        field(j, first, "act", m->na, "model_dependent", "actuator",
              "internal muscle activation state");
        field(j, first, "actuator_force", m->nu, "N_or_Nm", "actuator", "scalar actuator force");
        field(j, first, "qfrc_actuator", m->nv, "N_or_Nm", "generalized",
              "generalized actuator forces / joint torques");
        field(j, first, "ten_length", m->ntendon, "m", "tendon", "tendon length");
        field(j, first, "ten_velocity", m->ntendon, "m_per_s", "tendon", "tendon velocity");
        field(j, first, "site_pose", 7L * m->nsite, "m_and_unit_quat", "world",
              "per site: px,py,pz,qw,qx,qy,qz");
        field(j, first, "site_vel", 6L * m->nsite, "m_per_s_and_rad_per_s", "world",
              "per site: vx,vy,vz,wx,wy,wz");
        field(j, first, "contact_force", 3L * m->nsite, "N", "world",
              "per site: fx,fy,fz (first-pass summary)");
        field(j, first, "sensordata", m->nsensordata, "sensor_dependent", "sensor",
              "configured MuJoCo sensors, passthrough");
    }
    j << "\n  ]\n";

    j << "}\n";
    return j.str();
}

} // namespace biomech::runtime
