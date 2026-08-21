// model_manifest.hpp -- the single, shared mjModel-introspection routine.
//
// Both the runtime (bio_get_manifest, via manifest.cpp) and the native model
// packager's validator (tools/model_probe) build their model manifest from this
// one function, so there is exactly one place that derives runtime-facing
// mappings from an mjModel. It takes a raw const mjModel* and knows nothing
// about the Model wrapper, so the packager can use it without the rest of the
// runtime.
#ifndef BIOMECH_RUNTIME_MODEL_MANIFEST_HPP
#define BIOMECH_RUNTIME_MODEL_MANIFEST_HPP

#include <cstdint>
#include <string>
#include <vector>

struct mjModel_;
typedef struct mjModel_ mjModel;

namespace biomech::runtime {

struct ModelManifestOptions {
    std::string model_id = "biomech-model";
    std::string model_display_name;  // optional; defaults to model_id if empty
    std::string model_hash;          // caller-supplied source hash ("" if unknown)
    // Activation/state cadence. When > 0 the substep count and frame period are
    // derived from it and the model timestep (the real runtime policy). When 0,
    // the legacy fixed substeps_per_frame is reported as-is.
    double frame_interval_s = 0.010;
    uint32_t substeps_per_frame = 0;  // legacy override; 0 => derive from interval
    bool emit_qacc = false;
    // Active muscle-spindle afferent fusimotor mode (BioFusimotorMode). -1 means
    // "unset" (the packager/model_probe path, which has no runtime mode): the
    // manifest then publishes fusimotor_mode as null. The runtime passes the real
    // configured mode so consumers know whether afferent_ia is live.
    int fusimotor_mode = -1;
};

// Stable, load-time visualization description derived from MuJoCo's actuator
// transmission and spatial-tendon path. Points remain in their owning body's
// local frame; consumers compose them with body_pose every frame. A path is
// omitted when the model does not provide at least two spatial anchors.
struct MuscleVizPointDesc {
    uint32_t body_index = 0;
    uint32_t kind = 0;  // 0 proximal, 1 distal, 2 path, 3 wrap
    uint32_t source_type = 0;  // 0 site, 1 wrapping geom
    uint32_t source_index = 0;
    double local_pos[3] = {0.0, 0.0, 0.0};
};

struct MuscleVizGeometryDesc {
    uint32_t channel_index = 0;
    int32_t tendon_index = -1;
    uint32_t provenance_flags = 0;  // bit 0: sites, bit 1: wrapping geoms
    std::vector<MuscleVizPointDesc> points;
};

struct MuscleVizModelData {
    std::string channel_fingerprint;
    std::vector<MuscleVizGeometryDesc> geometries;
    std::vector<uint32_t> omitted_channels;
};

constexpr uint32_t kMaxMuscleVizPointsPerPath = 64;

// Resolve the geometry contract once from the immutable compiled model. This is
// shared by the runtime and model_probe so package manifests and AAR consumers
// receive identical channel identity and point data.
MuscleVizModelData build_muscle_viz_geometry(const mjModel* m);

// Serialize the model manifest (schema_version 4) as UTF-8 JSON. Includes counts,
// activation channels with muscle/activation-state detection, joints, tendons,
// sensors, sites, bodies, scene primitives, the afferent block, the external
// kinematic-fit descriptor (schema 3, ABI minor 7), the scratch pose evaluator
// descriptor (ABI minor 10), the CMC activation-trajectory descriptor (schema 4,
// ABI minor 8), and the state-field dictionary. Index-to-name
// mappings are stable and dense (MuJoCo id order).
std::string build_model_manifest_json(const mjModel* m, const ModelManifestOptions& opt);

}  // namespace biomech::runtime

#endif  // BIOMECH_RUNTIME_MODEL_MANIFEST_HPP
