// model_arg.hpp -- shared model-path resolution for the runtime apps.
//
// Accepts either a direct model file (.xml/.mjb) or a packaged model directory
// produced by tools/model_packager (which contains model/model.xml, and
// optionally model/model.mjb). This keeps the apps free of any hard-coded model
// or channel-count assumptions: the model dimensions and activation channels are
// always discovered from the loaded model's manifest at runtime.
#ifndef BIOMECH_APPS_MODEL_ARG_HPP
#define BIOMECH_APPS_MODEL_ARG_HPP

#include <filesystem>
#include <string>

namespace biomech::apps {

struct ResolvedModel {
    std::string path;   // the actual file to load
    bool is_mjb = false;
    bool ok = false;
    std::string error;
};

// Resolve a user-supplied model argument. If `arg` is a directory it is treated
// as a package: prefer <arg>/model/model.xml, then <arg>/model.xml, then a .mjb.
// If `arg` is a file, it is used directly.
inline ResolvedModel resolve_model_arg(const std::string& arg) {
    namespace fs = std::filesystem;
    ResolvedModel r;
    std::error_code ec;

    auto accept = [&](const fs::path& p) -> bool {
        if (fs::exists(p, ec)) {
            r.path = p.string();
            r.is_mjb = (p.extension() == ".mjb");
            r.ok = true;
            return true;
        }
        return false;
    };

    if (fs::is_directory(arg, ec)) {
        const fs::path dir(arg);
        if (accept(dir / "model" / "model.xml")) return r;
        if (accept(dir / "model.xml")) return r;
        if (accept(dir / "model" / "model.mjb")) return r;
        if (accept(dir / "model.mjb")) return r;
        r.error = "package directory has no model/model.xml (or model.xml/.mjb): " + arg;
        return r;
    }

    if (accept(fs::path(arg))) return r;
    r.error = "model path not found: " + arg;
    return r;
}

} // namespace biomech::apps

#endif // BIOMECH_APPS_MODEL_ARG_HPP
