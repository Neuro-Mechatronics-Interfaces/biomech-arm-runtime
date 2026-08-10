// fit_candidate.hpp -- definition of the opaque BioFitCandidate (ABI minor 7).
//
// The public header (biomech/biomech_api.h) forward-declares `struct
// BioFitCandidate`; this is its one definition, shared by the API translation unit
// (biomech_api.cpp, which allocates/frees it) and the runtime (runtime.cpp, which
// fills it from a Simulator FitResult and validates it on apply). It is an owned,
// self-contained value: the proposed generalized position plus diagnostics, tagged
// with the owning runtime instance and model generation for foreign/stale checks.
#ifndef BIOMECH_RUNTIME_FIT_CANDIDATE_HPP
#define BIOMECH_RUNTIME_FIT_CANDIDATE_HPP

#include <cstdint>
#include <vector>

#include "biomech/biomech_api.h"

struct BioFitCandidate {
    // Identity of the runtime that produced this candidate (a biomech::runtime::
    // Runtime*), compared for equality only -- never dereferenced through this
    // field. Rejects candidates applied to a different handle.
    const void* owner = nullptr;
    // Model generation at fit time; must equal the runtime's current generation at
    // apply time (a reset / restore advances it, making older candidates stale).
    uint64_t generation = 0;
    // Set once bio_apply_fit_candidate has staged this candidate; a second apply is
    // rejected.
    bool consumed = false;
    // Proposed generalized position (length nq), already within the joint limits.
    std::vector<double> qpos;
    // Diagnostics, exactly as returned by bio_fit_observations.
    BioFitDiagnostics diag{};
};

#endif // BIOMECH_RUNTIME_FIT_CANDIDATE_HPP
