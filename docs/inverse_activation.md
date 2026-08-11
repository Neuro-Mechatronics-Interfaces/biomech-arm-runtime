# Inverse activation: kinematic target → muscle activation — design & handoff

> **Implementation status (ABI minor 4).** The inverse pipeline is IMPLEMENTED in
> the runtime, C ABI, and Android JNI/Kotlin. What landed: the ABI bumped 0.3 → 0.4
> with `bio_inverse_activation` / `bio_inverse_activation_for_joints`, a new
> `BIO_ERR_INFEASIBLE` status, the pure static-optimization QP
> (`src/inverse/static_optimization.{hpp,cpp}`) compiled into both the core and
> portable libs, and Android `inverseActivation` / `inverseActivationForJoints`
> plus `ModelInfo.joints`. **Verified:** the static-optimization QP has a standalone
> MuJoCo-free unit test (`tests/inverse/test_static_optimization.cpp`, in the CI
> gate) that passes — feasible, redundant, weighted, bounds, and infeasible cases.
> The MuJoCo-coupled half (`mj_inverse` + moment-arm/gain assembly on a scratch
> `mjData`) was g++-object-compiled against the vendored MuJoCo 3.2.6 headers but
> **not behaviour-verified** (no local MuJoCo build), exactly as the ABI-minor-3
> features in [extrinsic_forces_and_afferents.md](extrinsic_forces_and_afferents.md)
> were. The acceptance items that need a running myoHand model (flexor-dominated
> activation, forward-replay round-trip, gravity load) are written up below as the
> verification plan for a MuJoCo-capable machine.

## Why

A downstream consumer (the MyoHID Android app) calibrates a per-digit EMG→muscle-activation adapter against a *target* activation. Its previous target was heuristic: "the muscles a lookup table names for this movement, all at the analog gauge level, everything else 0" — which ignores moment arms, gravity, muscle redundancy, and velocity terms. This feature exposes the physically-correct target instead: for a desired posture/trajectory, the muscle activations that would actually produce it under the model.

This is the inverse of the forward real-time path (`submitActivationFrame → physics → pollState`). It is **additive** and **control-plane**: it never touches the lock-free activation/state triple buffer, never runs on the poll/submit hot path, and does not perturb a running forward simulation beyond briefly taking the sim mutex.

## The two-stage pipeline

For a kinematic target `(qpos, qvel?, qacc?)`:

### 1. Inverse dynamics (MuJoCo)

On a **dedicated scratch `mjData`** (`inv_d_`, distinct from the live `d_`), set `qpos`, `qvel` (0 if omitted), `qacc` (0 if omitted → a quasi-static *hold*), then call `mj_inverse`. The result `d->qfrc_inverse` is the generalized force the actuators must supply, **already net of gravity, passive muscle force, and the Coriolis/centrifugal bias** (MuJoCo moves those to the other side of the inverse equation). So a gravity-loaded hold produces a nonzero antigravity `qfrc_inverse`, and the solve returns nonzero antigravity activation even at a "0" gauge level.

`mj_inverse` also populates the sparse transmission moments (`actuator_moment`/`moment_rownnz`/`moment_rowadr`/`moment_colind`) and the per-actuator `actuator_length`/`actuator_velocity` used next.

### 2. Static optimization (muscle redundancy → activation)

MuJoCo's actuator force is affine in the activation: `force_i = gain_i(l,v)·a_i + bias_i(l)`, where for a muscle actuator `gain_i` is the force-length-velocity curve value (`mju_muscleGain`, negative) and `bias_i` is the passive force (`mju_muscleBias`); affine/fixed actuators use their `gainprm`/`biasprm`. The joint-space balance `qfrc_actuator = Σ_i moment_i·force_i` must equal `qfrc_inverse`. Folding the gain into the constraint matrix makes the decision variable the activation directly:

```
A[dof, i] = moment_{i,dof} · gain_i
b[dof]    = qfrc_inverse[dof] − Σ_i moment_{i,dof} · bias_i        (net of passive)
```

and we solve the standard OpenSim/CMC static-optimization problem

```
minimize   Σ_i a_i²          (activation-squared objective)
subject to A a = b ,  0 ≤ a_i ≤ 1
```

returning `a` — one activation per actuator, in manifest order, length `channelCount` (== `nu`), each clamped to `[0,1]`. This is **identical in shape and order to what `submitActivationFrame` consumes**, so MyoHID can regress EMG features against it directly.

#### The solver (`src/inverse/static_optimization.cpp`)

A MuJoCo-free **bounded-variable least squares** (BVLS) active-set method on

```
minimize  ‖A a − b‖²  +  ε·Σ_i w_i a_i² ,   a ∈ [0,1]
```

The `ε·W` term (ε default 1e-6, weights default 1) makes every free-variable normal matrix strictly positive-definite, so each active-set iteration is a well-defined dense solve — robust even for a rank-deficient `A` or an infeasible target (then it returns the least-squares projection). The active set does the standard *drop* (clamp a violated free variable to its bound) + *add* (release a bound variable whose objective gradient points inward) loop; each step changes one variable's membership, so it terminates. `nu` is modest (muscle count), so the dense per-iteration solve is cheap, and this is a control-plane call, not the hot path.

- **Objective chosen:** minimize Σ aᵢ² (activation-squared). The solver also
  accepts per-actuator weights (to switch to Σ (fᵢ/F0ᵢ)² one would pass
  `w_i = 1/F0_i²`); the runtime currently passes uniform weights.
- **Feasibility:** the runtime sets the tolerance to `max(1e-6, 1e-3·‖b‖)` — a
  0.1 % relative residual with a small absolute floor. If the final residual
  `‖A a − b‖` exceeds it (muscles saturate before balancing the required force),
  the call returns **`BIO_ERR_INFEASIBLE`** and *still writes the best-effort
  clamped activation*, so a C caller sees both the status and the saturated
  vector — never a silent clamp. `BIO_OK` means within tolerance.

The QP kernel is unit-tested standalone (no MuJoCo) on synthetic moment/gain matrices: identity (feasible), `[1 1]` (equal min-effort split), weighted split (0.8/0.2), an antagonist pair (extensor stays silent), a bound-selection case, over-capacity (saturates at 1, residual reported), wrong-sign (floored at 0), and the empty-constraint case. This is the behaviour-verifiable contract MyoHID's `BiomechAdapterFitter` builds against.

## API

### C ABI ([include/biomech/biomech_api.h](../include/biomech/biomech_api.h))

```c
/* kinematics-in → activation-out. qvel/qacc NULL => quasi-static hold (0). */
int bio_inverse_activation(BioHandle* h,
                           const double* qpos, uint32_t nq,
                           const double* qvel /*or NULL*/,
                           const double* qacc /*or NULL*/, uint32_t nv,
                           double* out_activation, uint32_t nu);

/* joint-target hold: start from rest, set joints, zero vel/acc, solve. */
int bio_inverse_activation_for_joints(BioHandle* h,
                                      const uint32_t* joint_index, const double* value,
                                      uint32_t count, int normalized,
                                      double* out_activation, uint32_t nu);
```

`nq`/`nv`/`nu` must equal the model dimensions (`nu == channelCount`). Returns `BIO_OK`, `BIO_ERR_INFEASIBLE` (result still written), or `BIO_ERR_INVALID_ARGUMENT`. Both take the sim mutex briefly and run on the scratch `mjData`.

`bio_inverse_activation_for_joints` starts from keyframe 0 (or `qpos0` if the model has no keyframes), sets each listed joint, and holds (zero velocity/accel). `joint_index[k]` is a MuJoCo joint id from the manifest `joints` list; each must be a **single-DOF hinge or slide**. With `normalized != 0`, `value[k] ∈ [0,1]` maps across that joint's `range` (rejected if the joint has no finite range); otherwise `value[k]` is absolute (radians / metres).

### Optional site IK — NOT added

`bio_ik_site` (damped-least-squares reaching IK for a Cartesian site target) was considered and **deliberately not implemented**: the finger/wrist calibration is joint-space, so it is not needed, and a DLS site-IK loop is not compile/behaviour- verifiable here without MuJoCo. If a reaching use-case appears, it would be a further additive entry point (solve `qpos` for a site pose, then feed that `qpos` into `bio_inverse_activation`).

## Joint metadata (manifest / ModelInfo)

The joint list the consumer needs to address joints by name was already published in the manifest since `schema_version` 2 — the `joints` array carries `{index, name, type, qposadr, dofadr, limited, range[2]}` per joint (resolve-once, same rule as actuators/sites). No manifest structure changed for ABI minor 4; the Android `ModelInfo` now surfaces it as `joints: List<JointInfo>` with a `jointIndex(name)` helper. Sites are already exposed via `sitePose`. Availability of the inverse pipeline itself is gated on `bio_abi_version()` reporting minor ≥ 4.

## Consumer contract (MyoHID ↔ runtime)

- MyoHID's calibration movements are joint-space, graded 0→1 (thumb/index/middle/
  ring/little flexion & extension; wrist flexion/extension/radial/ulnar deviation).
  The runtime exposes joints generically — MyoHID composes movements, the runtime
  builds no movement taxonomy.
- MyoHID (or an offline precompute) calls the inverse solve per movement at a set
  of levels → `target_activation(movement, level)`, then regresses EMG features →
  that target. **Quasi-static (hold)** targets are the v1 need (`qvel`/`qacc`
  omitted); **velocity-aware** targets are the refinement (pass `qvel`/`qacc` from
  the pulse trajectory). Both are supported via the same entry points.
- Output is per-actuator activation in `[0,1]`, length `channelCount`, manifest
  order — regress against it directly.

## Verification plan (needs a MuJoCo build + packaged myoHand)

1. **Flexor dominance.** `bio_inverse_activation_for_joints` on a held index-MCP
   flexion posture returns activation dominated by that digit's flexors (FDS/FDP),
   near-zero on unrelated actuators, all in `[0,1]`.
2. **Forward round-trip.** Feed the returned activation back through the forward
   runtime at rest; it should reproduce (approximately) the input posture.
3. **Gravity respected.** With gravity enabled, a gravity-loaded hold returns
   nonzero antigravity activation even at a "0" level (compare gravity-on vs
   gravity-off `qfrc_inverse`).
4. **Infeasibility.** An out-of-range posture (beyond what the muscles can hold)
   returns `BIO_ERR_INFEASIBLE`, not a silent clamp.

## Discipline & non-goals

- Control-plane only: brief sim-mutex, scratch `mjData`, never the SPSC rings,
  never the poll/submit hot path. The forward real-time transport, muscle model,
  and existing manifest/state fields are unchanged (forward path byte-identical).
- Contacts are assumed absent at the target posture (free-space calibration
  postures); inverse dynamics through contact is out of scope.

## Dynamic trajectories and triphasic braking

The ABI-minor-4 entry points remain per-instant inverse/static-optimization solves. They cannot by themselves preserve sub-movement boundaries or replay activation dynamics, and a free-space static posture cannot reveal simultaneous zero-net-torque co-contraction. ABI minor 8 adds `bio_solve_cmc_trajectory` for buffered motion histories. It uses this same static-optimization second stage inside computed-torque forward replay so acceleration, antagonist deceleration, and agonist settling remain sequential. See [cmc_activation.md](cmc_activation.md).
