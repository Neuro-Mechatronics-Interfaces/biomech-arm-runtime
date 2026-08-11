// test_mesh_and_body_pose -- end-to-end C-ABI check of the ABI minor 6 additions:
// per-body world poses in BioStateFrame (body_pose) and the one-shot render mesh
// geometry export (bio_get_mesh_geometry). Runs against a real packaged model
// (argv[1] = model.xml); wired to myoHand, which carries per-bone meshes.
//
// This is the desktop counterpart to the Android instrumented tests
// (BiomechRuntimeInstrumentedTest.bodyPoseIsFiniteAndTracksQpos /
// meshGeometryReturnsValidBoneMeshes): it validates the native ABI directly.
// Returns nonzero on the first failure.
#include "biomech/biomech_api.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace {
int g_failures = 0;
void check(bool cond, const char* msg) {
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        ++g_failures;
    }
}

// Crude, dependency-free extraction of counts.<key> from the manifest JSON. The
// runtime manifest is machine-generated with a flat "counts" object, so a plain
// substring search suffices for a test.
long manifest_count(const std::string& json, const char* key) {
    const std::string needle = std::string("\"") + key + "\":";
    size_t p = json.find(needle);
    if (p == std::string::npos) return -1;
    p += needle.size();
    while (p < json.size() && (json[p] == ' ' || json[p] == '\t')) ++p;
    return std::strtol(json.c_str() + p, nullptr, 10);
}
} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s <model.xml>\n", argv[0]);
        return 2;
    }

    // ABI minor must expose the new surface.
    const uint32_t abi = bio_abi_version();
    const uint32_t minor = (abi >> 8) & 0xFF;
    check(minor >= 6, "ABI minor >= 6 (body_pose / mesh geometry)");

    BioConfig cfg;
    std::memset(&cfg, 0, sizeof(cfg));
    cfg.struct_size = sizeof(cfg);
    cfg.abi_version_major = BIOMECH_ABI_VERSION_MAJOR;
    cfg.model_xml_path = argv[1];
    cfg.start_running = 0; // paused: use deterministic bio_step_frame

    int status = BIO_OK;
    BioHandle* h = bio_create(&cfg, &status);
    if (!h) {
        std::fprintf(stderr, "FAIL: bio_create status=%d (%s)\n", status,
                     bio_status_string(status));
        return 1;
    }

    // nbody from the manifest, to check body_pose_count == 7 * nbody.
    size_t msz = 0;
    bio_get_manifest(h, nullptr, &msz);
    std::string manifest(msz, '\0');
    bio_get_manifest(h, manifest.data(), &msz);
    if (msz) manifest.resize(msz - 1);
    const long nbody = manifest_count(manifest, "nbody");
    check(nbody > 1, "manifest reports > 1 body");

    // --- body_pose: present, correctly sized, finite, world body is identity ---
    BioStateFrame sf;
    std::memset(&sf, 0, sizeof(sf));
    sf.struct_size = sizeof(sf);
    status = bio_poll_state(h, &sf);
    check(status == BIO_OK, "initial poll ok");
    check(sf.body_pose != nullptr, "body_pose pointer set");
    check(static_cast<long>(sf.body_pose_count) == 7 * nbody, "body_pose_count == 7*nbody");
    bool finite0 = true;
    for (uint32_t i = 0; i < sf.body_pose_count; ++i)
        if (!std::isfinite(sf.body_pose[i])) finite0 = false;
    check(finite0, "initial body_pose finite");
    if (sf.body_pose_count >= 7) {
        check(std::fabs(sf.body_pose[0]) < 1e-9 && std::fabs(sf.body_pose[1]) < 1e-9 &&
                  std::fabs(sf.body_pose[2]) < 1e-9,
              "world body at origin");
        check(std::fabs(sf.body_pose[3] - 1.0) < 1e-9, "world body identity quaternion");
    }

    // Snapshot the initial pose, then drive the model and confirm some body moves.
    std::vector<double> pose0(sf.body_pose, sf.body_pose + sf.body_pose_count);

    const uint32_t nu = sf.ctrl_count;
    std::vector<float> exc(nu, 0.05f);
    for (int frame = 1; frame <= 80; ++frame) {
        BioActivationFrame af;
        std::memset(&af, 0, sizeof(af));
        af.sequence = static_cast<uint64_t>(frame);
        af.source_time_ns = static_cast<int64_t>(frame) * 10'000'000;
        af.channel_count = nu;
        af.excitation = exc.data();
        bio_submit_activation(h, &af);
        bio_step_frame(h, 1);
    }
    std::memset(&sf, 0, sizeof(sf));
    sf.struct_size = sizeof(sf);
    check(bio_poll_state(h, &sf) == BIO_OK, "poll after stepping ok");
    bool finiteN = true;
    double max_delta = 0.0;
    for (uint32_t i = 0; i < sf.body_pose_count; ++i) {
        if (!std::isfinite(sf.body_pose[i])) finiteN = false;
        if (i < pose0.size()) max_delta = std::fmax(max_delta, std::fabs(sf.body_pose[i] - pose0[i]));
    }
    check(finiteN, "body_pose finite after stepping");
    check(max_delta > 1e-4, "some body pose moves with qpos");

    // --- bio_get_mesh_geometry: non-empty, valid body ids, local indices --------
    BioMeshGeometry mg;
    std::memset(&mg, 0, sizeof(mg));
    mg.struct_size = sizeof(mg);
    check(bio_get_mesh_geometry(h, &mg) == BIO_OK, "bio_get_mesh_geometry ok");
    check(mg.geom_count > 0, "model exposes render mesh geoms");
    // Cached / stable across calls.
    BioMeshGeometry mg2;
    std::memset(&mg2, 0, sizeof(mg2));
    mg2.struct_size = sizeof(mg2);
    bio_get_mesh_geometry(h, &mg2);
    check(mg2.geom_count == mg.geom_count && mg2.geoms == mg.geoms, "mesh geometry cached");

    for (uint32_t g = 0; g < mg.geom_count; ++g) {
        const BioMeshGeom& mgeom = mg.geoms[g];
        check(static_cast<long>(mgeom.body_index) >= 0 &&
                  static_cast<long>(mgeom.body_index) < nbody,
              "mesh body_index in range");
        check(mgeom.vertex_count > 0 && mgeom.vertices != nullptr, "mesh has vertices");
        check(mgeom.triangle_count > 0 && mgeom.indices != nullptr, "mesh has triangles");
        // local_quat is a unit quaternion.
        const double* q = mgeom.local_quat;
        const double qn = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        check(std::fabs(qn - 1.0) < 1e-6, "mesh local_quat is unit");
        // Every triangle index addresses this geom's own vertex block (mesh-local).
        bool idx_ok = true;
        bool vert_finite = true;
        for (uint32_t k = 0; k < mgeom.triangle_count * 3; ++k)
            if (mgeom.indices[k] < 0 || static_cast<uint32_t>(mgeom.indices[k]) >= mgeom.vertex_count)
                idx_ok = false;
        for (uint32_t k = 0; k < mgeom.vertex_count * 3; ++k)
            if (!std::isfinite(mgeom.vertices[k])) vert_finite = false;
        check(idx_ok, "mesh indices within vertex block");
        check(vert_finite, "mesh vertices finite");
        if (!idx_ok || !vert_finite) break; // avoid a flood on a broken geom
    }

    // --- muscle visualization geometry (ABI minor 9) --------------------------
    check(minor >= 9, "ABI minor >= 9 (muscle visualization geometry)");
    BioMuscleVizGeometry vg{};
    vg.struct_size = sizeof(vg);
    check(bio_get_muscle_viz_geometry(h, &vg) == BIO_OK, "muscle viz geometry ok");
    check(vg.channel_fingerprint != nullptr && std::strlen(vg.channel_fingerprint) == 16,
          "muscle viz channel fingerprint present");
    check(vg.geometry_count > 0, "muscle viz geometry non-empty");
    BioMuscleVizGeometry vg2{};
    vg2.struct_size = sizeof(vg2);
    check(bio_get_muscle_viz_geometry(h, &vg2) == BIO_OK &&
              vg2.geometries == vg.geometries &&
              vg2.channel_fingerprint == vg.channel_fingerprint,
          "muscle viz geometry cached");
    for (uint32_t g = 0; g < vg.geometry_count; ++g) {
        const BioMuscleVizGeom& geom = vg.geometries[g];
        check(geom.channel_index < sf.ctrl_count, "muscle viz channel index in range");
        check(geom.tendon_index >= 0 && geom.point_count >= 2 && geom.points != nullptr,
              "muscle viz path has tendon and anchors");
        check(geom.point_count <= 64, "muscle viz path stays within render budget");
        if (geom.point_count < 2 || !geom.points) continue;
        check(geom.points[0].kind == BIO_MUSCLE_VIZ_PROXIMAL,
              "muscle viz first point is proximal");
        check(geom.points[geom.point_count - 1].kind == BIO_MUSCLE_VIZ_DISTAL,
              "muscle viz last point is distal");
        for (uint32_t p = 0; p < geom.point_count; ++p) {
            check(geom.points[p].body_index < static_cast<uint32_t>(nbody),
                  "muscle viz body index in range");
            check(std::isfinite(geom.points[p].local_pos[0]) &&
                      std::isfinite(geom.points[p].local_pos[1]) &&
                      std::isfinite(geom.points[p].local_pos[2]),
                  "muscle viz local point finite");
        }
    }

    bio_destroy(h);

    if (g_failures == 0) {
        std::printf("OK: body_pose + mesh geometry (%ld bodies, %u mesh geoms)\n", nbody,
                    mg.geom_count);
        return 0;
    }
    std::fprintf(stderr, "%d failure(s)\n", g_failures);
    return 1;
}
