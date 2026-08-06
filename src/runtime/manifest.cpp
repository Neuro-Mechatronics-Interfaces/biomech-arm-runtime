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
    opt.substeps_per_frame = cfg.substeps_per_frame;
    opt.emit_qacc = cfg.emit_qacc;
    return build_model_manifest_json(model.handle(), opt);
}

} // namespace biomech::runtime
