// model.hpp -- owns the compiled MuJoCo model and the resolved, stable mapping
// from activation-channel names to actuator indices and from state fields to
// model dimensions. All name->index resolution happens here, exactly once.
#ifndef BIOMECH_SIM_MODEL_HPP
#define BIOMECH_SIM_MODEL_HPP

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "state/state_snapshot.hpp"

struct mjModel_;   // forward-declared MuJoCo types; only model.cpp includes mujoco.h
typedef struct mjModel_ mjModel;

namespace biomech::sim {

// One activation channel = one MuJoCo actuator.
struct Channel {
    std::string name;      // stable actuator name from the MJCF
    int actuator_id = -1;  // index into mjData.ctrl
    double minimum = 0.0;  // declared ctrl range (or [0,1] if unlimited)
    double maximum = 1.0;
};

struct NamedIndex {
    std::string name;
    int id = -1;
};

class Model {
public:
    ~Model();
    Model(const Model&) = delete;
    Model& operator=(const Model&) = delete;

    // Load a packaged MJCF (.xml) or compiled model (.mjb). If timestep_s > 0 it
    // overrides the model's <option timestep>. On failure returns nullptr and
    // fills `error`.
    static std::unique_ptr<Model> load(const std::string& xml_path,
                                       const std::string& mjb_path,
                                       double timestep_s, bool emit_qacc,
                                       std::string& error);

    const mjModel* handle() const { return m_; }
    mjModel* handle() { return m_; }

    const std::vector<Channel>& channels() const { return channels_; }
    const std::vector<int>& site_ids() const { return site_ids_; }
    const std::vector<NamedIndex>& sites() const { return sites_; }
    const state::Dims& dims() const { return dims_; }

    double timestep_s() const;
    const std::string& model_hash() const { return model_hash_; }

private:
    Model() = default;
    void resolve();

    mjModel* m_ = nullptr;
    std::vector<Channel> channels_;
    std::vector<NamedIndex> sites_;
    std::vector<int> site_ids_;
    state::Dims dims_;
    std::string model_hash_;
};

} // namespace biomech::sim

#endif // BIOMECH_SIM_MODEL_HPP
