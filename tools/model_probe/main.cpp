// model_probe -- native MuJoCo validator + introspector for the model packager.
//
// Loads a packaged MJCF with the SAME pinned MuJoCo the runtime links, proves it
// is deployable (mj_forward + zero-control steps + finite/warning checks), and
// emits a JSON document containing the shared model manifest plus a validation
// section. The Python packager invokes this so it never needs the MuJoCo Python
// bindings, and so mjModel introspection has a single C++ implementation
// (build_model_manifest_json), shared with the runtime's bio_get_manifest.
//
// Output: one JSON object on stdout, always. Exit 0 if ok, 1 if validation
// failed, 2 on usage error. Parse "ok" for the verdict; "error" explains a fail.
//
// Usage:
//   model_probe <model.xml> [--steps N] [--emit-mjb <out.mjb>]
//               [--model-id ID] [--model-display-name NAME] [--model-hash HEX]
#include "runtime/model_manifest.hpp"

#include <mujoco/mujoco.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

namespace {

std::string esc(const std::string& s) {
    std::string o;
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

bool all_finite(const mjtNum* v, int n) {
    for (int i = 0; i < n; ++i)
        if (!std::isfinite(v[i])) return false;
    return true;
}

int total_warnings(const mjData* d) {
    int t = 0;
    for (int i = 0; i < mjNWARNING; ++i) t += d->warning[i].number;
    return t;
}

// Print a failure JSON and return the exit code.
int fail(const std::string& entry, const std::string& why) {
    std::printf("{\"ok\":false,\"error\":\"%s\",\"entry\":\"%s\"}\n", esc(why).c_str(),
                esc(entry).c_str());
    return 1;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: model_probe <model.xml> [--steps N] [--emit-mjb out.mjb] "
                             "[--model-id ID] [--model-display-name NAME] [--model-hash HEX]\n");
        return 2;
    }

    std::string entry = argv[1];
    int steps = 20;
    std::string emit_mjb;
    biomech::runtime::ModelManifestOptions opt;
    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--steps" && i + 1 < argc) steps = std::atoi(argv[++i]);
        else if (a == "--emit-mjb" && i + 1 < argc) emit_mjb = argv[++i];
        else if (a == "--model-id" && i + 1 < argc) opt.model_id = argv[++i];
        else if (a == "--model-display-name" && i + 1 < argc) opt.model_display_name = argv[++i];
        else if (a == "--model-hash" && i + 1 < argc) opt.model_hash = argv[++i];
        else {
            std::fprintf(stderr, "unknown argument: %s\n", a.c_str());
            return 2;
        }
    }

    // --- Load ---------------------------------------------------------------
    char err[1024] = {0};
    mjModel* m = mj_loadXML(entry.c_str(), nullptr, err, sizeof(err));
    if (!m) return fail(entry, err[0] ? err : "mj_loadXML failed");

    // --- Runtime sanity: forward + zero-control steps + finite/warning check -
    mjData* d = mj_makeData(m);
    if (!d) {
        mj_deleteModel(m);
        return fail(entry, "mj_makeData failed");
    }

    std::string val_error;
    bool finite_ok = true;
    mj_forward(m, d);
    finite_ok = all_finite(d->qpos, m->nq) && all_finite(d->qvel, m->nv) &&
                all_finite(d->qacc, m->nv) && all_finite(d->actuator_force, m->nu) &&
                all_finite(d->sensordata, m->nsensordata);
    if (!finite_ok) val_error = "non-finite state after mj_forward";

    if (finite_ok) {
        for (int i = 0; i < m->nu; ++i) d->ctrl[i] = 0.0;
        for (int s = 0; s < steps && finite_ok; ++s) {
            mj_step(m, d);
            finite_ok = all_finite(d->qpos, m->nq) && all_finite(d->qvel, m->nv);
            if (!finite_ok) val_error = "non-finite state during zero-control stepping";
        }
    }
    const int warnings = total_warnings(d);
    if (finite_ok && warnings != 0) val_error = "mjWarning raised during validation";
    const bool ok = finite_ok && warnings == 0;

    // --- Optional .mjb round trip ------------------------------------------
    std::string mjb_json;
    if (ok && !emit_mjb.empty()) {
        mj_saveModel(m, emit_mjb.c_str(), nullptr, 0);
        char err2[1024] = {0};
        mjModel* mb = mj_loadModel(emit_mjb.c_str(), nullptr);
        bool reload_ok = (mb != nullptr);
        bool dims_match = false;
        if (reload_ok) {
            dims_match = (mb->nq == m->nq && mb->nv == m->nv && mb->nu == m->nu && mb->na == m->na);
            mj_deleteModel(mb);
        } else {
            std::snprintf(err2, sizeof(err2), "mj_loadModel(.mjb) failed");
        }
        mjb_json = std::string(",\"mjb\":{\"emitted\":true,\"path\":\"") + esc(emit_mjb) +
                   "\",\"reload_ok\":" + (reload_ok ? "true" : "false") +
                   ",\"dims_match\":" + (dims_match ? "true" : "false") + "}";
    }

    // --- Build the shared model manifest ------------------------------------
    const std::string manifest = biomech::runtime::build_model_manifest_json(m, opt);

    // --- Emit --------------------------------------------------------------
    std::printf("{\"ok\":%s,", ok ? "true" : "false");
    if (!ok) std::printf("\"error\":\"%s\",", esc(val_error).c_str());
    std::printf("\"validation\":{\"entry\":\"%s\",\"mujoco_version\":\"%s\",\"steps\":%d,"
                "\"finite\":%s,\"warnings\":%d},",
                esc(entry).c_str(), mj_versionString(), steps, finite_ok ? "true" : "false",
                warnings);
    // Embed the manifest object verbatim under "model".
    std::printf("\"model\":%s%s}\n", manifest.c_str(), mjb_json.c_str());

    mj_deleteData(d);
    mj_deleteModel(m);
    return ok ? 0 : 1;
}
