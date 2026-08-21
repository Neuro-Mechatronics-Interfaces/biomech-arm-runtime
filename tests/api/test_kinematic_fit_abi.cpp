// test_kinematic_fit_abi -- end-to-end C-ABI check of the ABI minor 7 external
// kinematic fit: bio_fit_observations (IMAGE_2D + WORLD_3D), candidate inspection,
// bio_apply_fit_candidate, deferred application at the next simulation boundary,
// and stale / foreign / consumed / joint-limit rejection. Runs against a real
// packaged model (argv[1] = model.xml); wired to myoElbow, whose r_elbow_flex is a
// limited hinge so the joint-limit path is exercised.
//
// The runtime is created PAUSED so bio_step_frame gives a deterministic, wall-clock
// independent simulation boundary: a fit applied while paused must NOT be visible
// until the next bio_step_frame, which is exactly what the deferral assertions check.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "biomech/biomech_api.h"

namespace {
int g_fail = 0;
void check(bool cond, const char* msg) {
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        ++g_fail;
    }
}

long manifest_count(const std::string& json, const char* key) {
    const std::string needle = std::string("\"") + key + "\":";
    size_t p = json.find(needle);
    if (p == std::string::npos) return -1;
    p += needle.size();
    while (p < json.size() && (json[p] == ' ' || json[p] == '\t')) ++p;
    return std::strtol(json.c_str() + p, nullptr, 10);
}

// Poll qpos into `out` (sized nq). Returns the poll status.
int poll_qpos(BioHandle* h, std::vector<double>& out) {
    BioStateFrame sf;
    std::memset(&sf, 0, sizeof(sf));
    sf.struct_size = sizeof(sf);
    int st = bio_poll_state(h, &sf);
    if (st != BIO_OK) return st;
    out.assign(sf.qpos, sf.qpos + sf.qpos_count);
    return BIO_OK;
}

// Poll and return site_pose (7 * nsite) into `out`; also report ctrl_count (nu).
int poll_site_pose(BioHandle* h, std::vector<double>& out, uint32_t* nu = nullptr) {
    BioStateFrame sf;
    std::memset(&sf, 0, sizeof(sf));
    sf.struct_size = sizeof(sf);
    int st = bio_poll_state(h, &sf);
    if (st != BIO_OK) return st;
    out.assign(sf.site_pose, sf.site_pose + sf.site_pose_count);
    if (nu) *nu = sf.ctrl_count;
    return BIO_OK;
}

double inf_norm_diff(const std::vector<double>& a, const std::vector<double>& b) {
    double m = 0.0;
    const size_t n = a.size() < b.size() ? a.size() : b.size();
    for (size_t i = 0; i < n; ++i) m = std::fmax(m, std::fabs(a[i] - b[i]));
    return m;
}

BioConfig make_cfg(const char* xml) {
    BioConfig cfg;
    std::memset(&cfg, 0, sizeof(cfg));
    cfg.struct_size = sizeof(cfg);
    cfg.abi_version_major = BIOMECH_ABI_VERSION_MAJOR;
    cfg.model_xml_path = xml;
    cfg.start_running = 0;  // paused: deterministic bio_step_frame boundary
    return cfg;
}
}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s <model.xml>\n", argv[0]);
        return 2;
    }

    const uint32_t minor = (bio_abi_version() >> 8) & 0xFF;
    check(minor >= 10, "ABI minor >= 10 (scratch pose evaluator)");

    BioConfig cfg = make_cfg(argv[1]);
    int status = BIO_OK;
    BioHandle* h = bio_create(&cfg, &status);
    if (!h) {
        std::fprintf(stderr, "bio_create status=%d\n", status);
        return 1;
    }

    size_t msz = 0;
    bio_get_manifest(h, nullptr, &msz);
    std::string manifest(msz, '\0');
    bio_get_manifest(h, manifest.data(), &msz);
    if (msz) manifest.resize(msz - 1);
    const long nq = manifest_count(manifest, "nq");
    const long nsite = manifest_count(manifest, "nsite");
    const long nbody = manifest_count(manifest, "nbody");
    check(nq > 0 && nsite > 0 && nbody > 0, "manifest counts sane (nq, nsite, nbody)");
    check(manifest.find("\"kinematic_fit\"") != std::string::npos,
          "manifest advertises kinematic_fit");
    check(manifest.find("\"schema_version\": 4") != std::string::npos, "manifest schema_version 4");

    // Base state. Sites (muscle via-points etc.) are offset from joint axes, so
    // their world position has a nonzero Jacobian -- the natural registration
    // target (unlike a body ORIGIN, which may sit on its joint and not translate).
    uint32_t nu = 0;
    std::vector<double> base_qpos, base_site;
    check(poll_qpos(h, base_qpos) == BIO_OK, "poll base qpos");
    check(poll_site_pose(h, base_site, &nu) == BIO_OK, "poll base site_pose");
    check(static_cast<long>(base_site.size()) == 7 * nsite, "site_pose sized 7*nsite");

    // Build a GENUINELY REACHABLE target: drive the model with muscle excitation to
    // a new posture, record its site positions, then reset back to base. Fitting
    // base -> those positions must reduce the residual (a qpos reaching them exists).
    // Drive the AGONIST group only (the upper half of the actuators) so a joint
    // clearly rotates off its rest limit: co-contracting every muscle cancels, and
    // a model can rest AT a joint limit where the antagonist group cannot move it
    // (myoElbow starts fully extended: channels 0-2 are triceps/extensors, 3-5 are
    // biceps/brachialis flexors). Driving the flexors flexes the elbow into range.
    std::vector<float> exc(nu, 0.0f);
    for (uint32_t i = nu / 2; i < nu; ++i) exc[i] = 1.0f;
    for (int frame = 1; frame <= 150; ++frame) {
        BioActivationFrame af;
        std::memset(&af, 0, sizeof(af));
        af.sequence = static_cast<uint64_t>(frame);
        af.source_time_ns = static_cast<int64_t>(frame) * 10'000'000;
        af.channel_count = nu;
        af.excitation = exc.data();
        bio_submit_activation(h, &af);
        bio_step_frame(h, 1);
    }
    std::vector<double> target_site;
    check(poll_site_pose(h, target_site) == BIO_OK, "poll target site_pose");
    bio_reset(h, nullptr);  // back to base (advances the model generation)
    std::vector<double> base_qpos2;
    poll_qpos(h, base_qpos2);
    check(inf_norm_diff(base_qpos2, base_qpos) < 1e-9, "reset returns to base qpos");

    // Observe sites at their target-posture positions. Observe ALL sites: in a serial
    // chain the proximal sites do not move with a distal joint (their Jacobian is
    // zero and they contribute nothing), so a small cap could miss every mover.
    const uint32_t max_obs = 64;
    const uint32_t nsite_u = static_cast<uint32_t>(nsite);
    std::vector<BioObservation> obs;
    for (uint32_t s = 0; s < nsite_u && obs.size() < max_obs; ++s) {
        BioObservation o;
        std::memset(&o, 0, sizeof(o));
        o.target_type = BIO_OBS_TARGET_SITE;
        o.target_id = s;
        o.point[0] = static_cast<float>(target_site[7 * s + 0]);
        o.point[1] = static_cast<float>(target_site[7 * s + 1]);
        o.point[2] = static_cast<float>(target_site[7 * s + 2]);
        o.confidence = 1.0f;
        obs.push_back(o);
    }
    check(!obs.empty(), "at least one site to observe");

    auto make_batch = [&](std::vector<BioObservation>& v, uint32_t space,
                          const BioCameraMetadata* cam) {
        BioObservationBatch batch;
        std::memset(&batch, 0, sizeof(batch));
        batch.struct_size = sizeof(batch);
        batch.space = space;
        batch.capture_time_ns = 123456789;
        batch.observation_count = static_cast<uint32_t>(v.size());
        batch.observations = v.data();
        batch.camera = cam;
        return batch;
    };

    // --- WORLD_3D happy path ---------------------------------------------------
    BioObservationBatch batch = make_batch(obs, BIO_OBS_SPACE_WORLD_3D, nullptr);
    BioFitDiagnostics diag;
    std::memset(&diag, 0, sizeof(diag));
    diag.struct_size = sizeof(diag);
    BioFitCandidate* cand = nullptr;
    status = bio_fit_observations(h, &batch, nullptr, &cand, &diag);
    check(status == BIO_OK && cand != nullptr, "world fit ok");
    check(diag.space == BIO_OBS_SPACE_WORLD_3D, "diag space world");
    check(diag.observation_count == obs.size(), "diag observation_count");
    check(diag.matched_count == obs.size(), "diag matched_count");
    check(diag.rejected_count == 0, "diag rejected_count 0");
    check(diag.capture_time_ns == 123456789, "diag capture time echoed");
    check(diag.residual_rms_before > 0.0, "residual before > 0");
    check(diag.residual_rms_after <= diag.residual_rms_before, "residual not increased");
    check(diag.residual_rms_after < diag.residual_rms_before, "residual improved");
    check(diag.model_generation >= 1, "candidate bound to a generation");
    check(diag.iterations >= 1, "at least one GN iteration");

    // Candidate diagnostics accessor matches.
    BioFitDiagnostics diag2;
    std::memset(&diag2, 0, sizeof(diag2));
    diag2.struct_size = sizeof(diag2);
    check(bio_fit_candidate_get_diagnostics(cand, &diag2) == BIO_OK, "get diagnostics ok");
    check(diag2.matched_count == diag.matched_count &&
              diag2.residual_rms_after == diag.residual_rms_after,
          "candidate diagnostics consistent");

    // Candidate qpos differs from base; wrong nq rejected.
    std::vector<double> cand_qpos(static_cast<size_t>(nq));
    check(bio_fit_candidate_get_qpos(cand, cand_qpos.data(), static_cast<uint32_t>(nq)) == BIO_OK,
          "get candidate qpos ok");
    check(bio_fit_candidate_get_qpos(cand, cand_qpos.data(), static_cast<uint32_t>(nq) + 1) ==
              BIO_ERR_INVALID_ARGUMENT,
          "get candidate qpos rejects wrong nq");
    const double cand_delta = inf_norm_diff(cand_qpos, base_qpos);
    check(cand_delta > 1e-9, "candidate qpos differs from base");
    check(std::fabs(diag.max_abs_dq - cand_delta) < 1e-9, "max_abs_dq matches candidate delta");

    // --- arbitrary candidate pose evaluation is scratch-only -------------------
    std::vector<double> reference_site(static_cast<size_t>(7 * nsite), 0.0);
    std::vector<double> reference_body(static_cast<size_t>(7 * nbody), 0.0);
    check(bio_evaluate_pose(h, cand_qpos.data(), static_cast<uint32_t>(nq),
                            reference_site.data(), static_cast<uint32_t>(reference_site.size()),
                            reference_body.data(), static_cast<uint32_t>(reference_body.size())) ==
              BIO_OK,
          "evaluate candidate pose ok");
    bool reference_finite = true;
    for (double v : reference_site) reference_finite = reference_finite && std::isfinite(v);
    for (double v : reference_body) reference_finite = reference_finite && std::isfinite(v);
    check(reference_finite, "candidate pose arrays finite");
    const std::vector<double> candidate_reference_site = reference_site;
    const std::vector<double> candidate_reference_body = reference_body;
    check(bio_evaluate_pose(h, base_qpos.data(), static_cast<uint32_t>(nq),
                            reference_site.data(), static_cast<uint32_t>(reference_site.size()),
                            reference_body.data(), static_cast<uint32_t>(reference_body.size())) ==
              BIO_OK,
          "evaluate base pose ok");
    check(inf_norm_diff(candidate_reference_site, reference_site) > 1e-9,
          "candidate site pose differs from base pose");
    check(inf_norm_diff(candidate_reference_body, reference_body) > 1e-9,
          "candidate body pose differs from base pose");
    std::vector<double> scratch_live_qpos;
    check(poll_qpos(h, scratch_live_qpos) == BIO_OK &&
              inf_norm_diff(scratch_live_qpos, base_qpos) == 0.0,
          "scratch pose evaluation did not mutate live qpos");
    check(bio_evaluate_pose(h, cand_qpos.data(), static_cast<uint32_t>(nq),
                            reference_site.data(), static_cast<uint32_t>(reference_site.size()) - 1,
                            reference_body.data(), static_cast<uint32_t>(reference_body.size())) ==
              BIO_ERR_INVALID_ARGUMENT,
          "scratch pose rejects wrong output size");

    // --- fit did NOT mutate live state ----------------------------------------
    std::vector<double> after_fit_qpos;
    check(poll_qpos(h, after_fit_qpos) == BIO_OK, "poll after fit");
    check(inf_norm_diff(after_fit_qpos, base_qpos) == 0.0, "fit did not mutate live qpos");

    // --- apply is DEFERRED to the next boundary --------------------------------
    check(bio_apply_fit_candidate(h, cand, BIO_FIT_LIMIT_CLAMP) == BIO_OK, "apply ok");
    std::vector<double> post_apply_qpos;
    check(poll_qpos(h, post_apply_qpos) == BIO_OK, "poll after apply");
    check(inf_norm_diff(post_apply_qpos, base_qpos) == 0.0,
          "apply is NOT visible before the next step (deferred to boundary)");

    // Second apply of the same candidate is rejected as consumed.
    check(bio_apply_fit_candidate(h, cand, BIO_FIT_LIMIT_CLAMP) == BIO_ERR_STALE_FRAME,
          "already-consumed candidate rejected");

    // --- next boundary applies it ----------------------------------------------
    check(bio_step_frame(h, 1) == BIO_OK, "step frame ok");
    std::vector<double> stepped_qpos;
    check(poll_qpos(h, stepped_qpos) == BIO_OK, "poll after step");
    // After one small physics step the live qpos should sit much closer to the
    // candidate than to the base -- proving the candidate (not gravity) drove it.
    check(inf_norm_diff(stepped_qpos, cand_qpos) < inf_norm_diff(stepped_qpos, base_qpos),
          "applied qpos is closer to the candidate than to the base");
    check(inf_norm_diff(stepped_qpos, base_qpos) > 0.25 * cand_delta,
          "applied qpos moved from base");
    bio_fit_candidate_destroy(cand);

    // --- foreign-handle rejection ----------------------------------------------
    bio_reset(h, nullptr);  // back to a clean base (also advances generation)
    BioObservationBatch b2 = make_batch(obs, BIO_OBS_SPACE_WORLD_3D, nullptr);
    BioFitCandidate* cand_foreign = nullptr;
    check(bio_fit_observations(h, &b2, nullptr, &cand_foreign, nullptr) == BIO_OK,
          "fit for foreign test");
    BioConfig cfg2 = make_cfg(argv[1]);
    BioHandle* h2 = bio_create(&cfg2, &status);
    check(h2 != nullptr, "second handle created");
    check(bio_apply_fit_candidate(h2, cand_foreign, BIO_FIT_LIMIT_CLAMP) == BIO_ERR_STALE_FRAME,
          "foreign-handle candidate rejected");
    bio_destroy(h2);
    bio_fit_candidate_destroy(cand_foreign);

    // --- stale-generation rejection --------------------------------------------
    BioObservationBatch b3 = make_batch(obs, BIO_OBS_SPACE_WORLD_3D, nullptr);
    BioFitCandidate* cand_stale = nullptr;
    check(bio_fit_observations(h, &b3, nullptr, &cand_stale, nullptr) == BIO_OK,
          "fit for stale test");
    bio_reset(h, nullptr);  // advances the model generation
    check(bio_apply_fit_candidate(h, cand_stale, BIO_FIT_LIMIT_CLAMP) == BIO_ERR_STALE_FRAME,
          "stale (post-reset) candidate rejected");
    bio_fit_candidate_destroy(cand_stale);

    // --- IMAGE_2D happy path ---------------------------------------------------
    // Project the reachable target site positions through a pinhole camera; fitting
    // base -> those pixels must reduce the reprojection residual.
    BioCameraMetadata cam;
    std::memset(&cam, 0, sizeof(cam));
    cam.struct_size = sizeof(cam);
    cam.image_width = 640;
    cam.image_height = 480;
    cam.fx = 600;
    cam.fy = 600;
    cam.cx = 320;
    cam.cy = 240;
    cam.cam_from_world_quat[0] = 1.0;  // identity rotation (w,x,y,z)
    cam.cam_from_world_pos[0] = 0.0;
    cam.cam_from_world_pos[1] = 0.0;
    cam.cam_from_world_pos[2] = 10.0;  // push every site well in front of the camera
    std::vector<BioObservation> img_obs;
    for (uint32_t s = 0; s < nsite_u && img_obs.size() < max_obs; ++s) {
        const double x = target_site[7 * s + 0], y = target_site[7 * s + 1],
                     z = target_site[7 * s + 2];
        const double zc = z + cam.cam_from_world_pos[2];
        if (zc <= 1e-6) continue;
        const double u = cam.fx * x / zc + cam.cx;
        const double v = cam.fy * y / zc + cam.cy;
        BioObservation o;
        std::memset(&o, 0, sizeof(o));
        o.target_type = BIO_OBS_TARGET_SITE;
        o.target_id = s;
        o.point[0] = static_cast<float>(u);
        o.point[1] = static_cast<float>(v);
        o.confidence = 1.0f;
        img_obs.push_back(o);
    }
    check(!img_obs.empty(), "image observations built");
    BioObservationBatch ibatch = make_batch(img_obs, BIO_OBS_SPACE_IMAGE_2D, &cam);
    BioFitDiagnostics idiag;
    std::memset(&idiag, 0, sizeof(idiag));
    idiag.struct_size = sizeof(idiag);
    BioFitCandidate* icand = nullptr;
    status = bio_fit_observations(h, &ibatch, nullptr, &icand, &idiag);
    check(status == BIO_OK && icand != nullptr, "image fit ok");
    check(idiag.space == BIO_OBS_SPACE_IMAGE_2D, "diag space image");
    check(idiag.matched_count == img_obs.size(), "image matched_count");
    check(idiag.residual_rms_after < idiag.residual_rms_before, "image residual improved (px)");
    bio_fit_candidate_destroy(icand);

    // --- deterministic rejection of malformed input ----------------------------
    {
        // Unknown site id.
        std::vector<BioObservation> bad = obs;
        bad[0].target_id = nsite_u;  // out of range
        BioObservationBatch bb = make_batch(bad, BIO_OBS_SPACE_WORLD_3D, nullptr);
        BioFitCandidate* c = nullptr;
        check(bio_fit_observations(h, &bb, nullptr, &c, nullptr) == BIO_ERR_INVALID_ARGUMENT &&
                  c == nullptr,
              "unknown target id rejected");
    }
    {
        // Unknown target kind.
        std::vector<BioObservation> bad = obs;
        bad[0].target_type = 7;
        BioObservationBatch bb = make_batch(bad, BIO_OBS_SPACE_WORLD_3D, nullptr);
        BioFitCandidate* c = nullptr;
        check(bio_fit_observations(h, &bb, nullptr, &c, nullptr) == BIO_ERR_INVALID_ARGUMENT,
              "unknown target kind rejected");
    }
    {
        // IMAGE_2D without camera metadata.
        BioObservationBatch bb = make_batch(img_obs, BIO_OBS_SPACE_IMAGE_2D, nullptr);
        BioFitCandidate* c = nullptr;
        check(bio_fit_observations(h, &bb, nullptr, &c, nullptr) == BIO_ERR_INVALID_ARGUMENT,
              "IMAGE_2D without camera rejected");
    }
    {
        // Non-finite point.
        std::vector<BioObservation> bad = obs;
        bad[0].point[0] = std::nanf("");
        BioObservationBatch bb = make_batch(bad, BIO_OBS_SPACE_WORLD_3D, nullptr);
        BioFitCandidate* c = nullptr;
        check(bio_fit_observations(h, &bb, nullptr, &c, nullptr) == BIO_ERR_INVALID_ARGUMENT,
              "non-finite point rejected");
    }
    {
        // Every point zero-confidence -> matched 0 -> rejected, diag still filled.
        std::vector<BioObservation> zc = obs;
        for (auto& o : zc) o.confidence = 0.0f;
        BioObservationBatch bb = make_batch(zc, BIO_OBS_SPACE_WORLD_3D, nullptr);
        BioFitDiagnostics zd;
        std::memset(&zd, 0, sizeof(zd));
        zd.struct_size = sizeof(zd);
        BioFitCandidate* c = nullptr;
        check(bio_fit_observations(h, &bb, nullptr, &c, &zd) == BIO_ERR_INVALID_ARGUMENT,
              "all-zero-confidence batch rejected");
        check(zd.matched_count == 0 && zd.rejected_count == zc.size(),
              "diag reports zero matched, all rejected");
    }
    {
        // Structurally short batch struct_size.
        BioObservationBatch bb = make_batch(obs, BIO_OBS_SPACE_WORLD_3D, nullptr);
        bb.struct_size = 4;  // too small
        BioFitCandidate* c = nullptr;
        check(bio_fit_observations(h, &bb, nullptr, &c, nullptr) == BIO_ERR_INVALID_ARGUMENT,
              "short batch struct_size rejected");
    }

    // --- joint-limit policy: a far-away target saturates limited joints --------
    bio_reset(h, nullptr);
    std::vector<double> site_far;
    poll_site_pose(h, site_far);
    std::vector<BioObservation> far_obs;
    for (uint32_t s = 0; s < nsite_u && far_obs.size() < max_obs; ++s) {
        BioObservation o;
        std::memset(&o, 0, sizeof(o));
        o.target_type = BIO_OBS_TARGET_SITE;
        o.target_id = s;
        o.point[0] = static_cast<float>(site_far[7 * s + 0] + 50.0);  // absurdly far
        o.point[1] = static_cast<float>(site_far[7 * s + 1] + 50.0);
        o.point[2] = static_cast<float>(site_far[7 * s + 2] + 50.0);
        o.confidence = 1.0f;
        far_obs.push_back(o);
    }
    BioObservationBatch fbatch = make_batch(far_obs, BIO_OBS_SPACE_WORLD_3D, nullptr);
    BioFitDiagnostics fdiag;
    std::memset(&fdiag, 0, sizeof(fdiag));
    fdiag.struct_size = sizeof(fdiag);
    BioFitCandidate* fcand = nullptr;
    check(bio_fit_observations(h, &fbatch, nullptr, &fcand, &fdiag) == BIO_OK, "far fit ok");
    if (fdiag.clamped_joint_count > 0) {
        // REJECT refuses a limit-saturating candidate; CLAMP applies it (already
        // limit-respecting). We need a fresh candidate for the second apply.
        check(bio_apply_fit_candidate(h, fcand, BIO_FIT_LIMIT_REJECT) == BIO_ERR_INFEASIBLE,
              "REJECT refuses a limit-saturating candidate");
        BioFitCandidate* fcand2 = nullptr;
        bio_fit_observations(h, &fbatch, nullptr, &fcand2, nullptr);
        check(bio_apply_fit_candidate(h, fcand2, BIO_FIT_LIMIT_CLAMP) == BIO_OK,
              "CLAMP applies the limit-respecting candidate");
        bio_fit_candidate_destroy(fcand2);
        std::printf("joint-limit path exercised (%u joints clamped)\n", fdiag.clamped_joint_count);
    } else {
        std::printf(
            "note: model saturated no joint limits; REJECT/CLAMP divergence not exercised\n");
    }
    bio_fit_candidate_destroy(fcand);

    // NULL-safety.
    bio_fit_candidate_destroy(nullptr);
    check(bio_apply_fit_candidate(h, nullptr, BIO_FIT_LIMIT_CLAMP) == BIO_ERR_INVALID_ARGUMENT,
          "apply NULL candidate rejected");

    bio_destroy(h);

    if (g_fail == 0) {
        std::printf("OK: kinematic fit ABI (%ld sites)\n", nsite);
        return 0;
    }
    std::fprintf(stderr, "%d failure(s)\n", g_fail);
    return 1;
}
