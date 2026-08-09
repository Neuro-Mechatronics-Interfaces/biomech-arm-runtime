#include "state/state_extractor.hpp"

#include <mujoco/mujoco.h>

#include <cstring>

namespace biomech::state {

void extract(const mjModel* m, const mjData* d, const std::vector<int>& site_ids,
             bool emit_qacc, StateSnapshot& out) {
    // --- Generalized coordinates / dynamics -------------------------------
    if (!out.qpos.empty()) std::memcpy(out.qpos.data(), d->qpos, out.qpos.size() * sizeof(double));
    if (!out.qvel.empty()) std::memcpy(out.qvel.data(), d->qvel, out.qvel.size() * sizeof(double));
    if (emit_qacc && !out.qacc.empty())
        std::memcpy(out.qacc.data(), d->qacc, out.qacc.size() * sizeof(double));

    // ctrl is float in the ABI; mjData.ctrl is double. Narrow explicitly.
    for (size_t i = 0; i < out.ctrl.size(); ++i) out.ctrl[i] = static_cast<float>(d->ctrl[i]);

    if (!out.act.empty()) std::memcpy(out.act.data(), d->act, out.act.size() * sizeof(double));
    if (!out.actuator_force.empty())
        std::memcpy(out.actuator_force.data(), d->actuator_force,
                    out.actuator_force.size() * sizeof(double));
    if (!out.qfrc_actuator.empty())
        std::memcpy(out.qfrc_actuator.data(), d->qfrc_actuator,
                    out.qfrc_actuator.size() * sizeof(double));
    if (!out.ten_length.empty())
        std::memcpy(out.ten_length.data(), d->ten_length, out.ten_length.size() * sizeof(double));
    if (!out.ten_velocity.empty())
        std::memcpy(out.ten_velocity.data(), d->ten_velocity,
                    out.ten_velocity.size() * sizeof(double));
    if (!out.sensordata.empty())
        std::memcpy(out.sensordata.data(), d->sensordata, out.sensordata.size() * sizeof(double));

    // --- Per-body world poses (ABI minor 6) -------------------------------
    // 7 doubles per body: px,py,pz, qw,qx,qy,qz. mjData.xquat is already (w,x,y,z),
    // the SAME convention as site_pose, so this is a straight copy body body. Body 0
    // is the world body (identity at the origin). out.body_pose is empty for a caller
    // that never sizes it, so the copy is skipped.
    if (!out.body_pose.empty()) {
        const size_t nbody = out.body_pose.size() / 7;
        for (size_t b = 0; b < nbody; ++b) {
            double* bp = &out.body_pose[7 * b];
            bp[0] = d->xpos[3 * b + 0];
            bp[1] = d->xpos[3 * b + 1];
            bp[2] = d->xpos[3 * b + 2];
            bp[3] = d->xquat[4 * b + 0];
            bp[4] = d->xquat[4 * b + 1];
            bp[5] = d->xquat[4 * b + 2];
            bp[6] = d->xquat[4 * b + 3];
        }
    }

    // --- Selected site poses and velocities -------------------------------
    for (size_t k = 0; k < site_ids.size(); ++k) {
        const int sid = site_ids[k];

        // Pose: position + quaternion (w,x,y,z) in world frame.
        double* pose = &out.site_pose[7 * k];
        pose[0] = d->site_xpos[3 * sid + 0];
        pose[1] = d->site_xpos[3 * sid + 1];
        pose[2] = d->site_xpos[3 * sid + 2];
        double quat[4];
        mju_mat2Quat(quat, &d->site_xmat[9 * sid]);
        pose[3] = quat[0];
        pose[4] = quat[1];
        pose[5] = quat[2];
        pose[6] = quat[3];

        // Velocity: mj_objectVelocity gives [angular(3), linear(3)] in world;
        // the ABI publishes [linear(3), angular(3)], so reorder.
        double vel6[6];
        mj_objectVelocity(m, d, mjOBJ_SITE, sid, vel6, /*flg_local=*/0);
        double* sv = &out.site_vel[6 * k];
        sv[0] = vel6[3];
        sv[1] = vel6[4];
        sv[2] = vel6[5];
        sv[3] = vel6[0];
        sv[4] = vel6[1];
        sv[5] = vel6[2];

        // Contact force accumulates below; clear first.
        out.contact_force[3 * k + 0] = 0.0;
        out.contact_force[3 * k + 1] = 0.0;
        out.contact_force[3 * k + 2] = 0.0;
    }

    // --- Contact-force summary (first-pass; see docs/state_fields.md) ------
    // For each contact, resolve its 3D force into world coordinates and add it
    // to every selected site whose body participates in the contact. Sign is
    // the net force on that body. This is an approximate per-site summary, not a
    // per-geom breakdown.
    for (int c = 0; c < d->ncon; ++c) {
        const mjContact& con = d->contact[c];
        if (con.exclude) continue;

        double f6[6];
        mj_contactForce(m, d, c, f6);
        // Contact frame rows (world axes): normal = row0, tangents = rows 1,2.
        double fw[3] = {0, 0, 0};
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k) fw[k] += f6[j] * con.frame[3 * j + k];

        const int body1 = m->geom_bodyid[con.geom1];
        const int body2 = m->geom_bodyid[con.geom2];

        for (size_t s = 0; s < site_ids.size(); ++s) {
            const int sbody = m->site_bodyid[site_ids[s]];
            double sign = 0.0;
            if (sbody == body2) sign = +1.0; // force acts on geom2's body
            else if (sbody == body1) sign = -1.0;
            if (sign != 0.0) {
                out.contact_force[3 * s + 0] += sign * fw[0];
                out.contact_force[3 * s + 1] += sign * fw[1];
                out.contact_force[3 * s + 2] += sign * fw[2];
            }
        }
    }
}

} // namespace biomech::state
