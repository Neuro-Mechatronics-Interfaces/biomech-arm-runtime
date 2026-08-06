// output_profile.hpp -- curated output-subset support (Part I).
//
// The full state frame always exposes every site. An "output profile" is package
// metadata naming a recommended subset (fingertips + arm markers + a hand-root
// body) for common online use, e.g. an external EMG pipeline that only wants a
// handful of Cartesian landmarks rather than all 507 myoArm sites.
//
// This module is CONSUMER-SIDE and MuJoCo-free: it parses the profiles and the
// site list from a runtime manifest (bio_get_manifest / package model_manifest),
// resolves each profile's site/body NAMES to dense indices exactly ONCE, and then
// copies only the curated site data out of a full BioStateFrame with no per-frame
// string lookups. The public state ABI is unchanged -- consumers opt in.
//
// Site index semantics: the manifest "sites" array is in the same order as the
// state frame's site_pose / site_vel / contact_force blocks, so the k-th manifest
// site maps to site_pose[7*k .. 7*k+6]. resolve() records those k indices.
#ifndef BIOMECH_RUNTIME_OUTPUT_PROFILE_HPP
#define BIOMECH_RUNTIME_OUTPUT_PROFILE_HPP

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace biomech::runtime {

// A profile as declared in package metadata.
struct OutputProfileSpec {
    std::string name;
    std::vector<std::string> sites;
    std::vector<std::string> bodies;
    bool include_qpos = true;
    bool include_qvel = true;
    bool include_ctrl = true;
    bool include_act = true;
    bool include_actuator_force = true;
    bool include_tendon_state = false;
};

// A profile resolved against a specific model's manifest (indices computed once).
struct ResolvedProfile {
    std::string name;
    // For each requested site name (same order as spec.sites): its k-index into
    // the state frame's site blocks, or -1 if the model has no such site.
    std::vector<int> site_k;
    std::vector<std::string> site_names;
    // For each requested body name: its MuJoCo body id, or -1 if absent.
    std::vector<int> body_ids;
    std::vector<std::string> body_names;
    // Names that failed to resolve (for warn/reject policy reporting).
    std::vector<std::string> missing_sites;
    std::vector<std::string> missing_bodies;

    bool include_qpos = true, include_qvel = true, include_ctrl = true, include_act = true,
         include_actuator_force = true, include_tendon_state = false;

    bool fully_resolved() const { return missing_sites.empty() && missing_bodies.empty(); }
    size_t resolved_site_count() const {
        size_t n = 0;
        for (int k : site_k)
            if (k >= 0) ++n;
        return n;
    }
};

// Parse the "output_profiles" object of a manifest JSON into specs (empty if the
// manifest has none). Deterministic order (profiles sorted by name).
std::vector<OutputProfileSpec> parse_output_profiles(const std::string& manifest_json);

// Build a name -> k-index map from the manifest "sites" array (k = position in
// the array = position in the state frame's site blocks).
std::map<std::string, int> site_name_to_k(const std::string& manifest_json);

// Build a body name -> MuJoCo id map from the manifest "bodies" array.
std::map<std::string, int> body_name_to_id(const std::string& manifest_json);

// Resolve a spec against the site/body maps. Unknown names are recorded in
// missing_* and their entry is -1 (skip policy); the caller decides warn vs
// reject. Called once at initialization.
ResolvedProfile resolve_profile(const OutputProfileSpec& spec,
                                const std::map<std::string, int>& site_map,
                                const std::map<std::string, int>& body_map);

// Copy the profile's site poses (7 doubles each) out of a full site_pose array
// (7 * nsite doubles) into `out` (7 * resolved_site_count), skipping any site
// that did not resolve. No allocation beyond `out`'s resize. Analogous helpers
// exist for velocities (6 each) and contact forces (3 each).
void copy_profile_site_poses(const ResolvedProfile& p, const double* site_pose_full,
                             uint32_t full_count, std::vector<double>& out);
void copy_profile_site_vels(const ResolvedProfile& p, const double* site_vel_full,
                            uint32_t full_count, std::vector<double>& out);
void copy_profile_contact_forces(const ResolvedProfile& p, const double* contact_full,
                                 uint32_t full_count, std::vector<double>& out);

} // namespace biomech::runtime

#endif // BIOMECH_RUNTIME_OUTPUT_PROFILE_HPP
