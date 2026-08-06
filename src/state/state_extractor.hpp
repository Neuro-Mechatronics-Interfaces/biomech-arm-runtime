// state_extractor.hpp -- copy selected MuJoCo state into a StateSnapshot.
// Pure data copy; no stepping, no allocation (snapshot must be pre-allocated).
#ifndef BIOMECH_STATE_STATE_EXTRACTOR_HPP
#define BIOMECH_STATE_STATE_EXTRACTOR_HPP

#include <vector>

#include "state/state_snapshot.hpp"

struct mjModel_;
struct mjData_;
typedef struct mjModel_ mjModel;
typedef struct mjData_ mjData;

namespace biomech::state {

// Fill the kinematic/dynamic array fields of `out` from (m, d). `site_ids`
// selects which sites contribute to site_pose/site_vel/contact_force, in order.
// `out` must already be sized via out.allocate(dims). Scalars (timing, counters,
// flags) are the caller's responsibility.
void extract(const mjModel* m, const mjData* d, const std::vector<int>& site_ids,
             bool emit_qacc, StateSnapshot& out);

} // namespace biomech::state

#endif // BIOMECH_STATE_STATE_EXTRACTOR_HPP
