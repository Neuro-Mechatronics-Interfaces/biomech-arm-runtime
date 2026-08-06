#include "runtime/manifest.hpp"

#include "runtime/model_manifest.hpp"

namespace biomech::runtime {

// The runtime's manifest is exactly the shared model manifest, parameterized by
// the Model's source hash and the sim config. All mjModel introspection lives in
// build_model_manifest_json so there is a single source of truth (also used by
// the native model packager's validator).
std::string build_manifest_json(const sim::Model& model, const sim::SimConfig& cfg) {
    ModelManifestOptions opt;
    opt.model_id = "biomech-model";
    opt.model_hash = model.model_hash();
    opt.frame_interval_s = cfg.frame_interval_s;
    opt.substeps_per_frame = 0; // derive from the interval (the real policy)
    opt.emit_qacc = cfg.emit_qacc;
    opt.fusimotor_mode = static_cast<int>(cfg.fusimotor_mode);
    return build_model_manifest_json(model.handle(), opt);
}

} // namespace biomech::runtime
