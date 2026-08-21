#include "runtime/model_manifest.hpp"

#include <mujoco/mujoco.h>

#include <sstream>
#include <string>
#include <iomanip>

#include "afferent/spindle.hpp"
#include "simulation/substep_scheduler.hpp"

namespace biomech::runtime {
namespace {

std::string esc(const std::string& s) {
    std::string o;
    o.reserve(s.size() + 2);
    for (char c : s) {
        switch (c) {
            case '"':
                o += "\\\"";
                break;
            case '\\':
                o += "\\\\";
                break;
            case '\n':
                o += "\\n";
                break;
            case '\r':
                o += "\\r";
                break;
            case '\t':
                o += "\\t";
                break;
            default:
                o += c;
                break;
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

std::string channel_fingerprint(const mjModel* m) {
    // FNV-1a over the dense actuator index and UTF-8 channel name. Including the
    // index makes an accidental reorder observable even when names are unchanged.
    uint64_t hash = 1469598103934665603ULL;
    auto add = [&](unsigned char c) {
        hash ^= c;
        hash *= 1099511628211ULL;
    };
    for (int i = 0; i < m->nu; ++i) {
        const std::string name = name_or(m, mjOBJ_ACTUATOR, i, "actuator_");
        for (unsigned char c : std::to_string(i)) add(c);
        add(':');
        for (unsigned char c : name) add(c);
        add(';');
    }
    std::ostringstream out;
    out << std::hex << std::setfill('0') << std::setw(16) << hash;
    return out.str();
}

MuscleVizModelData build_muscle_viz_geometry_impl(const mjModel* m) {
    MuscleVizModelData result;
    result.channel_fingerprint = channel_fingerprint(m);
    for (int channel = 0; channel < m->nu; ++channel) {
        const bool is_muscle = (m->actuator_gaintype[channel] == mjGAIN_MUSCLE) ||
                               (m->actuator_biastype[channel] == mjBIAS_MUSCLE);
        if (!is_muscle || m->actuator_trntype[channel] != mjTRN_TENDON) {
            result.omitted_channels.push_back(static_cast<uint32_t>(channel));
            continue;
        }

        const int tendon = m->actuator_trnid[2 * channel];
        if (tendon < 0 || tendon >= m->ntendon) {
            result.omitted_channels.push_back(static_cast<uint32_t>(channel));
            continue;
        }

        MuscleVizGeometryDesc geometry;
        geometry.channel_index = static_cast<uint32_t>(channel);
        geometry.tendon_index = tendon;
        const int first = m->tendon_adr[tendon];
        const int count = m->tendon_num[tendon];
        if (first < 0 || count <= 0 || first + count > m->nwrap) {
            result.omitted_channels.push_back(static_cast<uint32_t>(channel));
            continue;
        }

        for (int k = 0; k < count; ++k) {
            const int wrap = first + k;
            const int type = m->wrap_type[wrap];
            MuscleVizPointDesc point;
            if (type == mjWRAP_SITE) {
                const int site = m->wrap_objid[wrap];
                if (site < 0 || site >= m->nsite) continue;
                point.body_index = static_cast<uint32_t>(m->site_bodyid[site]);
                point.source_type = 0;
                point.source_index = static_cast<uint32_t>(site);
                point.local_pos[0] = m->site_pos[3 * site + 0];
                point.local_pos[1] = m->site_pos[3 * site + 1];
                point.local_pos[2] = m->site_pos[3 * site + 2];
                geometry.provenance_flags |= 1u;
            } else if (type == mjWRAP_SPHERE || type == mjWRAP_CYLINDER) {
                const int geom = m->wrap_objid[wrap];
                if (geom < 0 || geom >= m->ngeom) continue;
                point.body_index = static_cast<uint32_t>(m->geom_bodyid[geom]);
                point.source_type = 1;
                point.source_index = static_cast<uint32_t>(geom);
                point.local_pos[0] = m->geom_pos[3 * geom + 0];
                point.local_pos[1] = m->geom_pos[3 * geom + 1];
                point.local_pos[2] = m->geom_pos[3 * geom + 2];
                geometry.provenance_flags |= 2u;
            } else {
                // Joints and pulleys affect tendon length but do not provide a
                // stable Cartesian point. Do not invent one from a name or screen
                // coordinate.
                continue;
            }
            geometry.points.push_back(point);
        }

        if (geometry.points.size() < 2 ||
            geometry.points.size() > kMaxMuscleVizPointsPerPath) {
            result.omitted_channels.push_back(static_cast<uint32_t>(channel));
            continue;
        }
        geometry.points.front().kind = 0;
        geometry.points.back().kind = 1;
        for (size_t k = 1; k + 1 < geometry.points.size(); ++k)
            geometry.points[k].kind = geometry.points[k].source_type == 1 ? 3 : 2;
        result.geometries.push_back(std::move(geometry));
    }
    return result;
}

}  // namespace

MuscleVizModelData build_muscle_viz_geometry(const mjModel* m) {
    return build_muscle_viz_geometry_impl(m);
}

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
    j << "  \"schema_version\": 4,\n";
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

    // Stable actuator-to-anatomical-path contract. The geometry is intentionally
    // sparse and body-local: Android transforms each point from the current
    // body_pose, while dynamic wrap topology remains a native-model concern.
    const MuscleVizModelData viz = build_muscle_viz_geometry(m);
    j << "  \"muscle_viz_geometry\": {\n"
      << "    \"schema_version\": 1,\n"
      << "    \"channel_fingerprint\": \"" << viz.channel_fingerprint << "\",\n"
      << "    \"coordinate_frame\": \"owning_body_local\",\n"
      << "    \"max_points_per_path\": " << kMaxMuscleVizPointsPerPath << ",\n"
      << "    \"activation_quantity\": \"ctrl_normalized_excitation\",\n"
      << "    \"pulse_semantics\": \"visual_onset_only_not_propagation_velocity\",\n"
      << "    \"geometries\": [";
    for (size_t g = 0; g < viz.geometries.size(); ++g) {
        const auto& geom = viz.geometries[g];
        if (g) j << ",";
        j << "\n      {\"channel_index\":" << geom.channel_index
          << ",\"tendon_index\":" << geom.tendon_index
          << ",\"provenance_flags\":" << geom.provenance_flags << ",\"points\":[";
        for (size_t p = 0; p < geom.points.size(); ++p) {
            const auto& point = geom.points[p];
            if (p) j << ",";
            j << "{\"body_index\":" << point.body_index << ",\"kind\":" << point.kind
              << ",\"source_type\":" << point.source_type
              << ",\"source_index\":" << point.source_index << ",\"local_pos\":["
              << point.local_pos[0] << "," << point.local_pos[1] << "," << point.local_pos[2]
              << "]}";
        }
        j << "]}";
    }
    j << "\n    ],\n    \"omitted_channel_indices\":[";
    for (size_t i = 0; i < viz.omitted_channels.size(); ++i) {
        if (i) j << ",";
        j << viz.omitted_channels[i];
    }
    j << "]\n  },\n";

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
              << esc(name_or(m, mjOBJ_TENDON, i, "tendon_"))
              << "\",\"limited\":" << (m->tendon_limited[i] ? "true" : "false") << ",\"range\":["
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

    // Scene primitives (ABI minor 3): the pre-declared, runtime-positionable pool.
    // "mocap" lists kinematically-anchored bodies addressable by bio_set_mocap_pose
    // via their 0-based mocap index (== mjData mocap slot); "dynamic_bodies" lists
    // free-joint props that fall under gravity. Both also carry the MuJoCo body id
    // so bio_set_body_wrench can target them. The pool size is fixed at package
    // time (mjModel is immutable); enable/disable a primitive by moving it or
    // zeroing contype/conaffinity, never by adding geometry at runtime.
    j << "  \"scene\": {\n    \"mocap\": [";
    {
        bool first = true;
        for (int b = 0; b < m->nbody; ++b) {
            const int mid = m->body_mocapid[b];
            if (mid < 0) continue;
            if (!first) j << ",";
            first = false;
            j << "\n      {\"mocap_index\":" << mid << ",\"body_id\":" << b << ",\"name\":\""
              << esc(name_or(m, mjOBJ_BODY, b, "body_")) << "\"}";
        }
    }
    j << "\n    ],\n    \"dynamic_bodies\": [";
    {
        bool first = true;
        for (int b = 1; b < m->nbody; ++b) {  // skip world body 0
            const int adr = m->body_jntadr[b];
            const bool freejoint =
                (m->body_jntnum[b] >= 1 && adr >= 0 && m->jnt_type[adr] == mjJNT_FREE);
            if (!freejoint) continue;
            if (!first) j << ",";
            first = false;
            j << "\n      {\"body_id\":" << b << ",\"name\":\""
              << esc(name_or(m, mjOBJ_BODY, b, "body_")) << "\"}";
        }
    }
    j << "\n    ]\n  },\n";

    // Afferent (muscle-spindle group-Ia) block (ABI minor 3). Publishes the active
    // fusimotor mode and, per MUSCLE actuator, the drive index and spindle params
    // used by afferent_ia. Muscle detection matches activation_channels' is_muscle
    // (transmission gain/bias == MUSCLE, never names). The drive is
    // actuator_length/velocity (fibre-ish), scaled by length_scale into the params'
    // units (mm by default). l_ref = actuator_length0 (rest) so the length term is
    // zero at rest; l0 = optimal fibre length. Default coefficients reproduce the
    // Prochazka & Gorassini hamstring fit and are NOT calibrated for arm muscles.
    {
        const biomech::afferent::SpindleParams def;  // default (hamstring) coefficients
        j << "  \"afferent\": {\n    \"fusimotor_mode\": ";
        if (opt.fusimotor_mode < 0)
            j << "null";
        else
            j << opt.fusimotor_mode;
        j << ",\n    \"units\": \"length_mm_velocity_mm_per_s\","
          << "\n    \"calibration_note\": \"default coefficients are the Prochazka & "
             "Gorassini hamstring fit; recalibrate per muscle for an arm model\","
          << "\n    \"spindle_muscles\": [";
        bool first = true;
        int sidx = 0;
        for (int i = 0; i < m->nu; ++i) {
            const bool is_muscle = (m->actuator_gaintype[i] == mjGAIN_MUSCLE) ||
                                   (m->actuator_biastype[i] == mjBIAS_MUSCLE);
            if (!is_muscle) continue;
            const double lr0 = m->actuator_lengthrange[2 * i + 0];
            const double lr1 = m->actuator_lengthrange[2 * i + 1];
            const double r0 = m->actuator_gainprm[i * mjNGAIN + 0];
            const double r1 = m->actuator_gainprm[i * mjNGAIN + 1];
            const double rspan = r1 - r0, lspan = lr1 - lr0;
            const double length_scale = 1000.0;
            double l0 = (rspan > 1e-9 && lspan > 0.0) ? (lspan / rspan) : m->actuator_length0[i];
            const double l_ref = m->actuator_length0[i] * length_scale;
            if (!first) j << ",";
            first = false;
            j << "\n      {\"index\":" << sidx++ << ",\"actuator_id\":" << i << ",\"name\":\""
              << esc(name_or(m, mjOBJ_ACTUATOR, i, "actuator_")) << "\""
              << ",\"l0\":" << l0 << ",\"l_ref\":" << l_ref << ",\"length_scale\":" << length_scale
              << ",\"params\":{\"k_v\":" << def.k_v << ",\"p_v\":" << def.p_v
              << ",\"k_l\":" << def.k_l << ",\"bias\":" << def.bias << ",\"k_emg\":" << def.k_emg
              << ",\"rate_max\":" << def.rate_max << "}}";
        }
        j << "\n    ]\n  },\n";
    }

    // External kinematic fit capability (ABI minor 7, schema 3). Advertises that the
    // runtime accepts bio_fit_observations batches and how their identifiers/frames
    // are interpreted. Observations resolve target ids against the "sites" and
    // "bodies" lists above; no new id space is introduced. Purely descriptive --
    // the authoritative id lists are still "sites"/"bodies".
    j << "  \"kinematic_fit\": {\n"
      << "    \"observation_spaces\": [\"IMAGE_2D\", \"WORLD_3D\"],\n"
      << "    \"observation_targets\": [\"SITE\", \"BODY\"],\n"
      << "    \"joint_limit_policies\": [\"CLAMP\", \"REJECT\"],\n"
      << "    \"world_3d\": {\"units\": \"m\", \"reference_frame\": \"world\", "
         "\"handedness\": \"right\", \"note\": \"same world frame as site_pose/body_pose\"},\n"
      << "    \"image_2d\": {\"units\": \"pixels\", \"origin\": \"top_left\", "
         "\"axes\": \"u_right_v_down\", \"camera_model\": \"pinhole_opencv\", "
         "\"extrinsics\": \"world_to_camera\", \"projection\": "
         "\"u=fx*Xc/Zc+cx, v=fy*Yc/Zc+cy (Zc>0)\"},\n"
      << "    \"applies_to\": \"qpos\", \"apply_boundary_hz\": 100, "
         "\"apply_multiplicity\": \"latest_wins\"\n"
      << "  },\n";

    // Scratch pose evaluation capability (ABI minor 10). This is the read-only
    // companion to kinematic_fit: callers can render a proposed qpos without
    // staging it into the live simulation.
    j << "  \"scratch_pose_evaluator\": {\n"
      << "    \"entry_point\": \"bio_evaluate_pose\",\n"
      << "    \"input\": \"arbitrary_qpos\",\n"
      << "    \"output\": \"site_pose_body_pose_world\",\n"
      << "    \"mutates_live_state\": false\n"
      << "  },\n";

    // Buffered computed-muscle-control capability (ABI minor 8, schema 4).
    j << "  \"cmc_activation_trajectory\": {\n"
      << "    \"entry_point\": \"bio_solve_cmc_trajectory\",\n"
      << "    \"input\": \"timestamped_qpos_history\",\n"
      << "    \"output\": \"model_ordered_activation_trajectory\",\n"
      << "    \"segmentation_modes\": [\"NONE\", \"CALLER\", \"RUNTIME\"],\n"
      << "    \"differentiator\": \"local_polynomial_nonuniform_time\",\n"
      << "    \"buffering\": \"acausal_windowed\",\n"
      << "    \"timestamps\": \"input_aligned_nanoseconds\",\n"
      << "    \"co_contraction_observability\": \"sequential_triphasic_only\",\n"
      << "    \"simultaneous_stiffness_prior\": \"optional_not_ground_truth\",\n"
      << "    \"live_state_mutation\": false\n"
      << "  },\n";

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
        // afferent_ia count == number of muscle actuators (spindle muscles).
        long nspindle = 0;
        for (int i = 0; i < m->nu; ++i)
            if ((m->actuator_gaintype[i] == mjGAIN_MUSCLE) ||
                (m->actuator_biastype[i] == mjBIAS_MUSCLE))
                ++nspindle;
        field(j, first, "afferent_ia", nspindle, "imp_per_s", "muscle",
              "group-Ia spindle firing rate per spindle muscle; NaN if fusimotor off");
        field(j, first, "body_pose", 7L * m->nbody, "m_and_unit_quat", "world",
              "per body: px,py,pz,qw,qx,qy,qz (index-aligned to the bodies list)");
    }
    j << "\n  ]\n";

    j << "}\n";
    return j.str();
}

}  // namespace biomech::runtime
