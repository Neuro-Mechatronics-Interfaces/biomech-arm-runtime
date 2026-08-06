#include "runtime/output_profile.hpp"

#include <algorithm>

#include "replay/json_mini.hpp"

namespace biomech::runtime {
namespace {

bool get_bool(const jsonmini::Value& obj, const char* key, bool dflt) {
    const jsonmini::Value& v = obj[key];
    return v.is_bool() ? v.as_bool() : dflt;
}

} // namespace

std::vector<OutputProfileSpec> parse_output_profiles(const std::string& manifest_json) {
    std::vector<OutputProfileSpec> out;
    bool ok = false;
    jsonmini::Value root = jsonmini::parse(manifest_json, &ok);
    if (!ok || !root.is_object()) return out;
    const jsonmini::Value& profiles = root["output_profiles"];
    if (!profiles.is_object()) return out;

    for (const auto& [name, pv] : profiles.as_object()) {
        if (!pv.is_object()) continue;
        OutputProfileSpec spec;
        spec.name = name;
        for (const auto& s : pv["sites"].as_array())
            if (s.is_string()) spec.sites.push_back(s.as_string());
        for (const auto& b : pv["bodies"].as_array())
            if (b.is_string()) spec.bodies.push_back(b.as_string());
        spec.include_qpos = get_bool(pv, "include_qpos", true);
        spec.include_qvel = get_bool(pv, "include_qvel", true);
        spec.include_ctrl = get_bool(pv, "include_ctrl", true);
        spec.include_act = get_bool(pv, "include_act", true);
        spec.include_actuator_force = get_bool(pv, "include_actuator_force", true);
        spec.include_tendon_state = get_bool(pv, "include_tendon_state", false);
        out.push_back(std::move(spec));
    }
    // Deterministic order.
    std::sort(out.begin(), out.end(),
              [](const OutputProfileSpec& a, const OutputProfileSpec& b) { return a.name < b.name; });
    return out;
}

std::map<std::string, int> site_name_to_k(const std::string& manifest_json) {
    std::map<std::string, int> map;
    bool ok = false;
    jsonmini::Value root = jsonmini::parse(manifest_json, &ok);
    if (!ok || !root.is_object()) return map;
    const jsonmini::Array& sites = root["sites"].as_array();
    for (size_t k = 0; k < sites.size(); ++k) {
        const std::string& nm = sites[k]["name"].as_string();
        if (!nm.empty()) map.emplace(nm, static_cast<int>(k));
    }
    return map;
}

std::map<std::string, int> body_name_to_id(const std::string& manifest_json) {
    std::map<std::string, int> map;
    bool ok = false;
    jsonmini::Value root = jsonmini::parse(manifest_json, &ok);
    if (!ok || !root.is_object()) return map;
    for (const auto& b : root["bodies"].as_array()) {
        const std::string& nm = b["name"].as_string();
        if (!nm.empty()) map.emplace(nm, static_cast<int>(b["index"].as_int(-1)));
    }
    return map;
}

ResolvedProfile resolve_profile(const OutputProfileSpec& spec,
                                const std::map<std::string, int>& site_map,
                                const std::map<std::string, int>& body_map) {
    ResolvedProfile r;
    r.name = spec.name;
    r.include_qpos = spec.include_qpos;
    r.include_qvel = spec.include_qvel;
    r.include_ctrl = spec.include_ctrl;
    r.include_act = spec.include_act;
    r.include_actuator_force = spec.include_actuator_force;
    r.include_tendon_state = spec.include_tendon_state;

    for (const std::string& s : spec.sites) {
        auto it = site_map.find(s);
        const int k = (it != site_map.end()) ? it->second : -1;
        r.site_k.push_back(k);
        r.site_names.push_back(s);
        if (k < 0) r.missing_sites.push_back(s);
    }
    for (const std::string& b : spec.bodies) {
        auto it = body_map.find(b);
        const int id = (it != body_map.end()) ? it->second : -1;
        r.body_ids.push_back(id);
        r.body_names.push_back(b);
        if (id < 0) r.missing_bodies.push_back(b);
    }
    return r;
}

namespace {
template <int Stride>
void copy_blocks(const ResolvedProfile& p, const double* full, uint32_t full_count,
                 std::vector<double>& out) {
    out.clear();
    out.reserve(p.resolved_site_count() * Stride);
    for (int k : p.site_k) {
        if (k < 0) continue;
        const uint32_t base = static_cast<uint32_t>(k) * Stride;
        if (base + Stride > full_count) continue; // guard against a size mismatch
        for (int i = 0; i < Stride; ++i) out.push_back(full[base + i]);
    }
}
} // namespace

void copy_profile_site_poses(const ResolvedProfile& p, const double* site_pose_full,
                             uint32_t full_count, std::vector<double>& out) {
    copy_blocks<7>(p, site_pose_full, full_count, out);
}
void copy_profile_site_vels(const ResolvedProfile& p, const double* site_vel_full,
                            uint32_t full_count, std::vector<double>& out) {
    copy_blocks<6>(p, site_vel_full, full_count, out);
}
void copy_profile_contact_forces(const ResolvedProfile& p, const double* contact_full,
                                 uint32_t full_count, std::vector<double>& out) {
    copy_blocks<3>(p, contact_full, full_count, out);
}

} // namespace biomech::runtime
