// model.hpp -- owns the compiled MuJoCo model and the resolved, stable mapping
// from activation-channel names to actuator indices and from state fields to
// model dimensions. All name->index resolution happens here, exactly once.
#ifndef BIOMECH_SIM_MODEL_HPP
#define BIOMECH_SIM_MODEL_HPP

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "afferent/spindle.hpp"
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

// One muscle-spindle-carrying muscle actuator, resolved once at load. The
// afferent block drives ia_rate() from mjData.actuator_length/velocity (the
// fibre-ish signal, not tendon length). length_scale converts the model's SI
// actuator length/velocity (m, m/s) into the units of `params` (mm, mm/s by
// default, so length_scale = 1000): this keeps the default Prochazka & Gorassini
// hamstring coefficients dimensionally consistent. params.l_ref is the resting
// fascicle length (actuator_length0) in those same units, so the length term is
// zero at rest. NOTE (calibration): the default hamstring gains do not transfer
// unchanged to arm muscles; recalibrate per muscle or renormalize. l0 is the
// muscle's optimal fibre length (m) for consumers that prefer L/L0 normalization.
struct SpindleMuscle {
    std::string name;      // actuator name (same as the activation channel)
    int actuator_id = -1;  // index into mjData.actuator_length / actuator_velocity
    double l0 = 0.0;       // optimal fibre length (m), 0 if not derivable
    double length_scale = 1000.0; // SI (m) -> params units (mm)
    afferent::SpindleParams params;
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
    const std::vector<SpindleMuscle>& spindle_muscles() const { return spindle_muscles_; }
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
    std::vector<SpindleMuscle> spindle_muscles_;
    state::Dims dims_;
    std::string model_hash_;
};

} // namespace biomech::sim

#endif // BIOMECH_SIM_MODEL_HPP
