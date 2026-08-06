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

    dims_.nq = static_cast<uint32_t>(m_->nq);
    dims_.nv = static_cast<uint32_t>(m_->nv);
    dims_.nu = static_cast<uint32_t>(m_->nu);
    dims_.na = static_cast<uint32_t>(m_->na);
    dims_.ntendon = static_cast<uint32_t>(m_->ntendon);
    dims_.nsite = static_cast<uint32_t>(m_->nsite);
    dims_.nsensordata = static_cast<uint32_t>(m_->nsensordata);
}

} // namespace biomech::sim
