// test_output_profile -- manifest-driven curated output subsets (Part I).
// Parses output_profiles + sites + bodies from a manifest JSON, resolves names
// to dense indices ONCE, and copies only the subset out of a full site array.
// MuJoCo-free; runs in the MuJoCo-free CI gate. Returns nonzero on first failure.
#include "runtime/output_profile.hpp"

#include <cstdio>
#include <string>
#include <vector>

using namespace biomech::runtime;

namespace {
int g_failures = 0;
void check(bool cond, const char* msg) {
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        ++g_failures;
    }
}

// A minimal manifest with five sites, three bodies, and one output profile that
// references four sites (one of which is absent) and one body.
const char* kManifest = R"JSON({
  "schema_version": 2,
  "model_id": "myoHand",
  "sites": [
    {"index": 0, "name": "THtip", "body": 3},
    {"index": 1, "name": "IFtip", "body": 4},
    {"index": 2, "name": "MFtip", "body": 5},
    {"index": 3, "name": "R.Radius_marker", "body": 2},
    {"index": 4, "name": "R.Ulna_marker", "body": 2}
  ],
  "bodies": [
    {"index": 0, "name": "world", "parent": 0},
    {"index": 1, "name": "scapula", "parent": 0},
    {"index": 2, "name": "hand_root", "parent": 1}
  ],
  "output_profiles": {
    "online_emg_default": {
      "sites": ["THtip", "IFtip", "R.Radius_marker", "NoSuchSite"],
      "bodies": ["hand_root"],
      "include_qpos": true,
      "include_qvel": true,
      "include_ctrl": true,
      "include_act": true,
      "include_actuator_force": true,
      "include_tendon_state": false
    }
  }
})JSON";
} // namespace

static void test_parse_and_resolve() {
    auto profiles = parse_output_profiles(kManifest);
    check(profiles.size() == 1, "one profile parsed");
    check(profiles[0].name == "online_emg_default", "profile name");
    check(profiles[0].sites.size() == 4, "four site names");
    check(profiles[0].bodies.size() == 1, "one body name");
    check(profiles[0].include_tendon_state == false, "include_tendon_state false");

    auto site_map = site_name_to_k(kManifest);
    auto body_map = body_name_to_id(kManifest);
    check(site_map.size() == 5, "five sites in map");
    check(site_map["MFtip"] == 2, "MFtip -> k=2");
    check(body_map["hand_root"] == 2, "hand_root -> id 2");

    ResolvedProfile r = resolve_profile(profiles[0], site_map, body_map);
    check(r.site_k.size() == 4, "four site slots");
    check(r.site_k[0] == 0, "THtip resolved to k=0");
    check(r.site_k[1] == 1, "IFtip resolved to k=1");
    check(r.site_k[2] == 3, "R.Radius_marker resolved to k=3");
    check(r.site_k[3] == -1, "NoSuchSite unresolved (-1)");
    check(r.resolved_site_count() == 3, "3 of 4 resolved");
    check(!r.fully_resolved(), "not fully resolved (one missing)");
    check(r.missing_sites.size() == 1 && r.missing_sites[0] == "NoSuchSite",
          "missing site recorded");
    check(r.body_ids.size() == 1 && r.body_ids[0] == 2, "hand_root body id resolved");
    check(r.missing_bodies.empty(), "no missing bodies");
}

static void test_copy_subset() {
    auto profiles = parse_output_profiles(kManifest);
    auto site_map = site_name_to_k(kManifest);
    auto body_map = body_name_to_id(kManifest);
    ResolvedProfile r = resolve_profile(profiles[0], site_map, body_map);

    // Full site_pose: 5 sites * 7 doubles; encode site k with base value 100*k.
    const uint32_t nsite = 5;
    std::vector<double> full(7 * nsite);
    for (uint32_t k = 0; k < nsite; ++k)
        for (int i = 0; i < 7; ++i) full[7 * k + i] = 100.0 * k + i;

    std::vector<double> subset;
    copy_profile_site_poses(r, full.data(), static_cast<uint32_t>(full.size()), subset);
    // 3 resolved sites (k=0,1,3) * 7 doubles.
    check(subset.size() == 3 * 7, "subset has 3 sites");
    check(subset[0] == 0.0 && subset[6] == 6.0, "first block is site k=0");
    check(subset[7] == 100.0 && subset[13] == 106.0, "second block is site k=1");
    check(subset[14] == 300.0 && subset[20] == 306.0, "third block is site k=3 (skipped 2)");

    // Velocity (6) and contact (3) strides.
    std::vector<double> vfull(6 * nsite, 0.0);
    for (uint32_t k = 0; k < nsite; ++k) vfull[6 * k] = 10.0 * k;
    std::vector<double> vsub;
    copy_profile_site_vels(r, vfull.data(), static_cast<uint32_t>(vfull.size()), vsub);
    check(vsub.size() == 3 * 6, "vel subset size");
    check(vsub[0] == 0.0 && vsub[6] == 10.0 && vsub[12] == 30.0, "vel subset picks k=0,1,3");

    std::vector<double> cfull(3 * nsite, 0.0);
    for (uint32_t k = 0; k < nsite; ++k) cfull[3 * k] = k + 1.0;
    std::vector<double> csub;
    copy_profile_contact_forces(r, cfull.data(), static_cast<uint32_t>(cfull.size()), csub);
    check(csub.size() == 3 * 3, "contact subset size");
    check(csub[0] == 1.0 && csub[3] == 2.0 && csub[6] == 4.0, "contact subset picks k=0,1,3");
}

static void test_no_profiles() {
    const char* bare = R"JSON({"schema_version":2,"sites":[{"index":0,"name":"X"}]})JSON";
    check(parse_output_profiles(bare).empty(), "no profiles -> empty");
    check(site_name_to_k(bare).size() == 1, "site map still works");
    check(body_name_to_id(bare).empty(), "no bodies -> empty");
}

int main() {
    test_parse_and_resolve();
    test_copy_subset();
    test_no_profiles();
    if (g_failures == 0) {
        std::printf("all output-profile tests passed\n");
        return 0;
    }
    std::fprintf(stderr, "%d output-profile test(s) failed\n", g_failures);
    return 1;
}
