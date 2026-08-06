// manifest_query.hpp -- read the fields the runtime apps (replay, viewer) need
// out of a bio_get_manifest / package model_manifest JSON document, ONCE at
// startup. Names -> indices are resolved here so the per-frame paths stay dense.
// Header-only and built on the MuJoCo-free json_mini reader.
#ifndef BIOMECH_APPS_MANIFEST_QUERY_HPP
#define BIOMECH_APPS_MANIFEST_QUERY_HPP

#include <cstdint>
#include <string>
#include <vector>

#include "replay/json_mini.hpp"

namespace biomech::apps {

struct ManifestChannel {
    std::string name;
    double minimum = 0.0;
    double maximum = 1.0;
    bool is_muscle = false;
    int act_index = -1; // index into the act[] array, or -1 if stateless
};

struct ManifestSite {
    std::string name;
    int body = -1;
};

struct ManifestBody {
    std::string name;
    int parent = -1;
};

struct ManifestInfo {
    bool ok = false;
    std::string model_id;
    std::string model_display_name;
    std::string model_hash;
    std::string package_hash; // from the package envelope, "" if unpackaged
    std::string mujoco_version;
    double activation_interval_s = 0.010;
    double physics_timestep_s = 0.002;
    uint32_t substeps_per_frame = 0;
    uint32_t nq = 0, nv = 0, nu = 0, na = 0, ntendon = 0, nsite = 0, nbody = 0;
    std::vector<ManifestChannel> channels;
    std::vector<ManifestSite> sites;
    std::vector<ManifestBody> bodies;

    std::vector<std::string> channel_names() const {
        std::vector<std::string> v;
        v.reserve(channels.size());
        for (const auto& c : channels) v.push_back(c.name);
        return v;
    }
};

inline ManifestInfo parse_manifest(const std::string& json) {
    ManifestInfo m;
    bool ok = false;
    jsonmini::Value root = jsonmini::parse(json, &ok);
    if (!ok || !root.is_object()) return m;
    m.ok = true;
    m.model_id = root["model_id"].as_string();
    m.model_display_name = root["model_display_name"].as_string();
    m.model_hash = root["model_hash"].as_string();
    m.mujoco_version = root["mujoco_version"].as_string();
    m.activation_interval_s = root["activation_interval_s"].as_number(0.010);
    m.physics_timestep_s = root["physics_timestep_s"].as_number(0.002);
    m.substeps_per_frame = static_cast<uint32_t>(root["substeps_per_frame"].as_int(0));

    // package_hash lives in the packaging envelope when present.
    if (root["package"].is_object())
        m.package_hash = root["package"]["package_hash"].as_string();

    const auto& counts = root["counts"];
    m.nq = static_cast<uint32_t>(counts["nq"].as_int(0));
    m.nv = static_cast<uint32_t>(counts["nv"].as_int(0));
    m.nu = static_cast<uint32_t>(counts["nu"].as_int(0));
    m.na = static_cast<uint32_t>(counts["na"].as_int(0));
    m.ntendon = static_cast<uint32_t>(counts["ntendon"].as_int(0));
    m.nsite = static_cast<uint32_t>(counts["nsite"].as_int(0));
    m.nbody = static_cast<uint32_t>(counts["nbody"].as_int(0));

    for (const auto& c : root["activation_channels"].as_array()) {
        ManifestChannel ch;
        ch.name = c["name"].as_string();
        ch.minimum = c["minimum"].as_number(0.0);
        ch.maximum = c["maximum"].as_number(1.0);
        ch.is_muscle = c["is_muscle"].as_bool(false);
        ch.act_index = static_cast<int>(c["act_index"].as_int(-1));
        m.channels.push_back(std::move(ch));
    }
    for (const auto& s : root["sites"].as_array()) {
        ManifestSite site;
        site.name = s["name"].as_string();
        site.body = static_cast<int>(s["body"].as_int(-1));
        m.sites.push_back(std::move(site));
    }
    for (const auto& b : root["bodies"].as_array()) {
        ManifestBody body;
        body.name = b["name"].as_string();
        body.parent = static_cast<int>(b["parent"].as_int(-1));
        m.bodies.push_back(std::move(body));
    }
    return m;
}

} // namespace biomech::apps

#endif // BIOMECH_APPS_MANIFEST_QUERY_HPP
