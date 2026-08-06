// manifest.hpp -- build the machine-readable JSON manifest returned by
// bio_get_manifest. The manifest is the single source of truth for channel
// names/indices/ranges and state-field layouts, so per-frame traffic can be
// dense arrays with no strings.
#ifndef BIOMECH_RUNTIME_MANIFEST_HPP
#define BIOMECH_RUNTIME_MANIFEST_HPP

#include <string>

#include "simulation/model.hpp"
#include "simulation/simulator.hpp"

namespace biomech::runtime {

// Serialize the immutable manifest for `model` under the given sim config.
std::string build_manifest_json(const sim::Model& model, const sim::SimConfig& cfg);

} // namespace biomech::runtime

#endif // BIOMECH_RUNTIME_MANIFEST_HPP
