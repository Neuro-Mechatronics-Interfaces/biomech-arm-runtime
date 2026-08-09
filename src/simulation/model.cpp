#include "simulation/model.hpp"

#include <mujoco/mujoco.h>

#include <cstdio>
#include <fstream>
#include <sstream>

#if defined(__ANDROID__)
#  include <android/log.h>
#endif

namespace biomech::sim {
namespace {

// FNV-1a over a byte range; used to stamp the model hash into manifests and
// serialized-state blobs so a checkpoint can be rejected if the model changed.
std::string fnv1a_hex(const std::string& bytes) {
    uint64_t h = 1469598103934665603ULL;
    for (unsigned char c : bytes) {
        h ^= c;
        h *= 1099511628211ULL;
    }
    char buf[19];
    std::snprintf(buf, sizeof(buf), "%016llx", static_cast<unsigned long long>(h));
    return std::string(buf);
}

std::string read_file_bytes(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return {};
    std::ostringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

} // namespace

Model::~Model() {
    if (m_) mj_deleteModel(m_);
}

std::unique_ptr<Model> Model::load(const std::string& xml_path, const std::string& mjb_path,
                                   double timestep_s, bool emit_qacc, std::string& error) {
    if (xml_path.empty() == mjb_path.empty()) {
        error = "exactly one of model_xml_path / model_mjb_path must be set";
        return nullptr;
    }

    char err[1024] = {0};
    mjModel* m = nullptr;
    std::string source_path;
    if (!xml_path.empty()) {
        source_path = xml_path;
        m = mj_loadXML(xml_path.c_str(), nullptr, err, sizeof(err));
    } else {
        source_path = mjb_path;
        m = mj_loadModel(mjb_path.c_str(), nullptr);
        if (!m) std::snprintf(err, sizeof(err), "mj_loadModel failed for %s", mjb_path.c_str());
    }
    if (!m) {
        error = err[0] ? err : "model load failed";
#if defined(__ANDROID__)
        // Surface the full MuJoCo parser/compiler error to logcat; the C ABI only
        // propagates a status code, so this is the diagnosable trail on-device.
        __android_log_print(3 /*ANDROID_LOG_ERROR*/, "biomech", "mj_loadXML failed for %s: %s",
                            source_path.c_str(), error.c_str());
#endif
        return nullptr;
    }

    if (timestep_s > 0.0) m->opt.timestep = timestep_s;

    std::unique_ptr<Model> model(new Model());
    model->m_ = m;
    model->dims_.emit_qacc = emit_qacc;
    model->model_hash_ = fnv1a_hex(read_file_bytes(source_path));
    model->resolve();
    return model;
}

double Model::timestep_s() const { return m_ ? m_->opt.timestep : 0.0; }

void Model::resolve() {
    // Activation channels: one per actuator, in actuator-index order.
    channels_.reserve(static_cast<size_t>(m_->nu));
    for (int i = 0; i < m_->nu; ++i) {
        Channel c;
        const char* nm = mj_id2name(m_, mjOBJ_ACTUATOR, i);
        c.name = nm ? nm : ("actuator_" + std::to_string(i));
        c.actuator_id = i;
        if (m_->actuator_ctrllimited[i]) {
            c.minimum = m_->actuator_ctrlrange[2 * i + 0];
            c.maximum = m_->actuator_ctrlrange[2 * i + 1];
        } else {
            c.minimum = 0.0; // muscle excitation default
            c.maximum = 1.0;
        }
        channels_.push_back(std::move(c));
    }

    // Selected sites for Cartesian pose/velocity/contact output: all model sites
    // (the manifest lists their names so consumers can pick palm/wrist/tips).
    sites_.reserve(static_cast<size_t>(m_->nsite));
    site_ids_.reserve(static_cast<size_t>(m_->nsite));
    for (int i = 0; i < m_->nsite; ++i) {
        NamedIndex ni;
        const char* nm = mj_id2name(m_, mjOBJ_SITE, i);
        ni.name = nm ? nm : ("site_" + std::to_string(i));
        ni.id = i;
        sites_.push_back(std::move(ni));
        site_ids_.push_back(i);
    }

    // Muscle-spindle set: one entry per MUSCLE actuator, in actuator-index order.
    // Muscle-ness is derived from the MuJoCo actuator transmission (gain or bias
    // model == MUSCLE), never from names -- identical to the manifest's is_muscle
    // rule. The afferent block drives ia_rate() from actuator_length/velocity, so
    // params are configured in millimetres (length_scale converts the model's SI
    // metres) with the resting fascicle length as l_ref so the length term is zero
    // at rest. The default coefficients are the Prochazka & Gorassini hamstring fit
    // and are NOT calibrated for arm muscles (see SpindleMuscle / docs).
    for (int i = 0; i < m_->nu; ++i) {
        const bool is_muscle =
            (m_->actuator_gaintype[i] == mjGAIN_MUSCLE) ||
            (m_->actuator_biastype[i] == mjBIAS_MUSCLE);
        if (!is_muscle) continue;

        SpindleMuscle sm;
        const char* nm = mj_id2name(m_, mjOBJ_ACTUATOR, i);
        sm.name = nm ? nm : ("actuator_" + std::to_string(i));
        sm.actuator_id = i;
        sm.length_scale = 1000.0; // m -> mm, so default hamstring gains apply

        // Optimal fibre length L0 (m): MuJoCo's muscle gain uses the compiled
        // feasible length range and the normalized operating range (gainprm[0:2],
        // default {0.75, 1.05}): L0 = (LR1 - LR0) / (range1 - range0). Guard the
        // degenerate cases (unset range / zero span) and fall back to the rest
        // length so downstream normalization never divides by zero.
        const double lr0 = m_->actuator_lengthrange[2 * i + 0];
        const double lr1 = m_->actuator_lengthrange[2 * i + 1];
        const double r0 = m_->actuator_gainprm[i * mjNGAIN + 0];
        const double r1 = m_->actuator_gainprm[i * mjNGAIN + 1];
        const double rspan = r1 - r0;
        const double lspan = lr1 - lr0;
        if (rspan > 1e-9 && lspan > 0.0) sm.l0 = lspan / rspan;

        // Resting fascicle length -> l_ref, in the params' units (mm). Using the
        // actuator length at qpos0 makes the static length term vanish at rest.
        sm.params.l_ref = m_->actuator_length0[i] * sm.length_scale;
        if (sm.l0 <= 0.0) sm.l0 = m_->actuator_length0[i];

        spindle_muscles_.push_back(std::move(sm));
    }

    dims_.nq = static_cast<uint32_t>(m_->nq);
    dims_.nv = static_cast<uint32_t>(m_->nv);
    dims_.nu = static_cast<uint32_t>(m_->nu);
    dims_.na = static_cast<uint32_t>(m_->na);
    dims_.ntendon = static_cast<uint32_t>(m_->ntendon);
    dims_.nsite = static_cast<uint32_t>(m_->nsite);
    dims_.nsensordata = static_cast<uint32_t>(m_->nsensordata);
    dims_.nspindle = static_cast<uint32_t>(spindle_muscles_.size());
    dims_.nbody = static_cast<uint32_t>(m_->nbody);
}

} // namespace biomech::sim
