# biomech_inverse_targets exporter (schema v4, isometric torque targets)

Generates `biomech_inverse_targets.json` — a subject-independent table of
physically-derived muscle-activation targets — by running the ABI-**0.5.0**
static-optimization solve of a real MuJoCo build of biomech-runtime offline. The
MyoHID app aligns these to EMG channels **by actuator name** and regresses
EMG → muscle activation against them. One file per model serves every wearer.

## Why v3 = torque (supersedes v1 posture / v2 rate)

The consumer regresses EMG → activation, and **sEMG amplitude tracks joint
TORQUE, not joint angle**. Holding or moving a finger in free space needs almost
no force, so a posture/motion target is physically degenerate for this purpose
(v1 quasi-static finger flex ≡ ext; v2's rate axis co-contracted antagonists and
saturated). Targeting a **torque** instead: producing a flexion torque *requires*
flexors, the minimum-effort solution carries no antagonist co-contraction, and it
is isometric (no velocity axis, no force-velocity saturation). The targets come
out agonist-dominant, flex/ext-separable, graded, zero-at-rest, and MLP-friendly.

## Run

```
python tools/inverse_targets_export/export_inverse_targets.py \
  --model  models/packaged/myoHand/model/model.xml \
  --dll    build/windows-prebuilt-release-msvc/bin/biomech.dll \
  --out    <app-repo>/app/src/main/assets/biomech/inverse_targets/biomech_inverse_targets.json \
  [--assets android/MyoHID/app/src/main/assets/biomech_inverse_targets.json]
```

Needs the biomech DLL (via `ctypes`) plus `mujoco==3.2.6` + `numpy` (dev deps, for
the moment/passive-force construction). Confirms `bio_abi_version() >= 0x000500` at
start. `mujoco.dll` must sit next to `biomech.dll`. Output is deterministic
(byte-identical across runs).

Prerequisite: a real MuJoCo **build** of biomech-runtime exposing
`bio_solve_activation_for_generalized_force` (build string `biomech 0.5.0`).

---

## Official v4 schema (for the app parser)

```jsonc
{
  "schema_version": 4,                       // integer, == 4
  "target_kind": "torque_isometric",         // DEFAULT movement kind (string tag)
  "model_id": "myoHand",                      // string
  "levels": [0.0, 0.25, 0.5, 0.75, 1.0],      // DEFAULT schedule: torque fraction of tau_max
  "channels": ["ECRL", "ECRB", ...],          // nu actuator names; align BY NAME (order is free)
  "rest": [ /* nu zeros */ ],                 // zero-baseline: EMG at rest -> zero activation
  "movements": {
    // EXACTLY 14 keys: thumb_flex, thumb_ext, index_flex, index_ext,
    // middle_flex, middle_ext, ring_flex, ring_ext, little_flex, little_ext,
    // wrist_flex, wrist_ext, wrist_radial, wrist_ulnar
    "index_flex": [                 // [level][channel]  (2-D)
      [ /*L0: nu floats*/ ], [ /*L1*/ ], [ /*L2*/ ], [ /*L3*/ ], [ /*L4*/ ]
    ],
    "index_ext": [                  // dense 11-level schedule (see movement_schedules)
      [ /*L0*/ ], /* ... */, [ /*L10*/ ]
    ]
    /* ... 12 more ... */
  },
  "movement_schedules": {           // v4: per-movement OVERRIDES of levels/target_kind.
                                    // Present ONLY for movements that deviate from the
                                    // top-level defaults (the weak digit extensors).
    "index_ext": {
      "target_kind": "torque_isometric_sinusoid",
      "levels": [0.0, 0.05, 0.1, 0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.45, 0.5],
      "cue": { "mode": "sinusoid", "period_s": 8.0, "peak_fraction": 0.5, "cycles": 3 }
    }
    /* thumb_ext, middle_ext, ring_ext, little_ext: same shape */
  }
}
```

**Effective schedule (app parser contract).** For each movement `m` the effective
level schedule is `movement_schedules[m].levels` when present, else the top-level
`levels`; the effective kind is `movement_schedules[m].target_kind` when present, else
the top-level `target_kind`. A movement absent from `movement_schedules` behaves
exactly as v3 (discrete static holds). `movement_schedules` may be absent entirely
(pure-v3 tables), in which case every movement uses the defaults.

**Shape contract:** `movements[m].length == levels_for(m).length` (per-movement, **not**
the global `levels`); each `movements[m][i].length == channels.length == nu`; every
value ∈ `[0,1]`; `rest.length == nu` (all zeros). Index as
`movements[movement][levelIndex][channelIndex]`, where `levelIndex` runs over that
movement's own schedule.

Still the **same 2-D `[level][channel]` shape as v1/v3** (no `rates` axis). v4 over v3:
`schema_version` is 4 and `movement_schedules` adds per-movement dense
sinusoidal-sweep schedules for the weak digit extensors (below). Everything else is
unchanged, so a v3-only reader that ignores `movement_schedules` still parses the
discrete flex/wrist movements correctly (but would mis-read the extensor level count —
readers MUST honour the per-movement schedule).

### Dense sinusoidal extension schedule (`torque_isometric_sinusoid`)

The digit EXTENSORS (`thumb_ext`, `index_ext`, `middle_ext`, `ring_ext`,
`little_ext` — EDC2-5, EIP, EDM, EPL/EPB/APL) are weak, low-dynamic-range, and share
EDC across digits, so the coarse 5-point full-effort static hold conditions the
EMG→activation regression poorly and asks for an extension the wearer can barely
grade. v4 gives them a **dense, monotone, low-amplitude** schedule — 11 fractions
`0 … 0.5` of `tau_max` (peak activation ≈ 0.45, well under the 0.9 ceiling) — that the
wearer ramps through as a **slow sinusoid** (`cue`: rest → peak → rest over `period_s`,
repeated `cycles` times). `levels` is the monotone target LUT; the app maps sinusoid
phase → nearest level. This sweeps the weak extensor band finely instead of snapping
to a few discrete holds. Wrist extensors are strong and keep the discrete schedule;
flexion is unchanged. `tau_max` (below) is still tuned to fraction 1.0 — the extension
schedule simply stops at 0.5, so the tuned scales stay comparable across flex/ext.

---

## Method (per movement, torque level along the movement's own schedule)

1. **Neutral posture** `qpos = qpos0` (myoHand ships no keyframe).
2. **Target torque** `qfrc = level · tau_max · tau_dir`, where `tau_dir` is the unit
   generalized force the movement's **agonist muscles** produce at the neutral
   posture, on the movement's own joints:
   `tau_dir = normalize( Σ_agonist moment_a · gain_a )`. This is the isometric joint
   torque characteristic of the movement (index flexion = the torque FDS2+FDP2
   make). Being muscle-consistent, its **sign is correct by construction** and it
   does not force antagonist co-contraction from multi-joint coupling.
   *(An endpoint force `J(tip)^T·F` was tried first per the task framing; for the
   index, FDP2's coupling across MCP/PIP/DIP made the min-effort solve co-contract
   EIP/EDC regardless of the force sign, so the agonist-moment torque replaced it.)*
3. **Constrain only the movement's own joints** (`constrained_dofs`); wrist/forearm
   are left FREE, so a multi-joint muscle's proximal moment isn't cancelled by
   spurious wrist co-contraction. Critical for the thumb — FPL/EPL have *larger*
   wrist than thumb moment arms; without this, ECU dominated "thumb flexion".
4. **Weight intrinsic hand muscles high** (`activation_weights`) — opponens,
   interossei (RI/UI), lumbricals (LU). Surface forearm EMG cannot observe them, so
   the torque resolves onto the observable **extrinsic** muscles instead. Without
   this the min-effort solve makes an interosseous #1 for finger movements.
5. **Zero-at-rest (active-only).** The static-opt's `b` carries the muscle passive
   bias, so `solve(qfrc=0)` at qpos0 is a nonzero passive-cancellation baseline
   (EDC2≈0.66). We target active force only by passing `qfrc = tau + p`,
   `p[dof] = Σ_i moment_i,dof · muscle_bias_i`, so the solver's internal
   `b = (tau+p) − p = tau`; hence `level 0 → all-zero` exactly.
6. `activation = bio_solve_activation_for_generalized_force(qpos0, tau+p, weights, cdofs)`.
7. `tau_max` is tuned per movement (bisection) so the full-level peak over all
   channels ≈ 0.9 — strong but nothing pinned at 1.0.

The **movement → joint / agonist mapping lives here** (the app is joint-agnostic);
the thumb uses MP+IP only (CMC dropped — APL/abductors live there). Flexion senses
were verified empirically via tendon shortening (`diag_length.py`).

### Tuned `tau_max` (N·m, peak agonist ≈ 0.9 at level 1)

| movement | tau_max | movement | tau_max |
|---|---|---|---|
| index_flex | 3.59 | index_ext | 0.77 |
| middle_flex | 4.91 | middle_ext | 0.77 |
| ring_flex | 1.84 | ring_ext | 0.85 |
| little_flex | 1.13 | little_ext | 1.23 |
| thumb_flex | 2.03 | thumb_ext | 1.07 |
| wrist_flex | 17.49 | wrist_ext | 8.64 |
| wrist_radial | 12.61 | wrist_ulnar | 8.97 |

---

## New C ABI (ABI minor 4 → 5, additive)

```c
/* Isometric static-opt with a caller-supplied generalized-force RHS. Places the
 * model at qpos (qvel=qacc=0), returns min-effort activations producing qfrc.
 * activation_weights (len nu, or NULL): per-actuator redundancy cost.
 * constrained_dofs (len nv of 0/1, or NULL): which DOFs the target is enforced on
 * (0 => that DOF left free). BIO_ERR_INFEASIBLE still writes best-effort. */
int bio_solve_activation_for_generalized_force(
    BioHandle* h, const double* qpos, uint32_t nq,
    const double* qfrc, uint32_t nv, double* out_activation, uint32_t nu,
    const double* activation_weights /*or NULL*/,
    const uint8_t* constrained_dofs  /*or NULL: all constrained*/);

/* Gravity + passive hold torque at qpos (mj_inverse, qvel=qacc=0). */
int bio_bias_force(BioHandle* h, const double* qpos, uint32_t nq,
                   double* out_qfrc, uint32_t nv);
```

Surfaced through `src/api/biomech_api.cpp` → `runtime` → `simulator` (reusing the
validated static-optimization stage), and mirrored in the Android JNI
(`NativeBridge.solveActivationForGeneralizedForce` / `biasForce`) and Kotlin
(`BiomechRuntime.solveActivationForGeneralizedForce` / `biasForce`). Control-plane
ops (sim mutex, scratch mjData); never on the hot path. The `activation_weights`
and `constrained_dofs` arguments beyond the original task signature are both
optional (NULL preserves the plain solve) and were needed to meet the acceptance
(intrinsic exclusion; per-digit isolation). AAR `biomech.libraryVersion` = 0.5.0.

---

## Acceptance / eval (`eval_v3.py`) — OVERALL: PASS

On the delta-above-rest vector (rest = zeros) at full level:

| movement | #1 | agonist #1 | no antagonist top-3 | graded |
|---|---|---|---|---|
| thumb_flex | FPL | ✓ | ✓ | ✓ |
| thumb_ext | EPL | ✓ | ✓ | ✓ |
| index_flex | FDP2 | ✓ | ✓ | ✓ |
| index_ext | EDC2 | ✓ | ✓ | ✓ |
| middle_flex | FDS3 | ✓ | ✓ | ✓ |
| middle_ext | EDC3 | ✓ | ✓ | ✓ |
| ring_flex | FDP4 | ✓ | ✓ | ✓ |
| ring_ext | EDC4 | ✓ | ✓ | ✓ |
| little_flex | FDP5 | ✓ | ✓ | ✓ |
| little_ext | EDC5 | ✓ | ✓ | ✓ |
| wrist_flex | FCU | ✓ | ✓ | ✓ |
| wrist_ext | ECRL | ✓ | ✓ | ✓ |
| wrist_radial | ECRL | ✓ | ✓ | ✓ |
| wrist_ulnar | FCU | ✓ | ✓ | ✓ |

- **Separability:** all 7 flex/ext pairs cosine ≈ 0.00 (< 0.3). ✓
- **Grading:** every agonist increases monotonically along its schedule; **level 0 = all-zero**. ✓
- **Extension low-band:** the 5 sinusoid extensor movements peak at activation ≈ 0.45
  (< the 0.9 ceiling) — the dense low sweep, not full effort. ✓
- **Saturation:** 0/100 cells pinned at 1.0 (< 5%). **Infeasible:** 0/100.
  (100 = 9 discrete movements × 5 levels + 5 sinusoid extensors × 11 levels.)
- **Solver validated** (`validate_v3.py`, `diag_crosscheck.py`): `bio_bias_force`
  matches MuJoCo `mj_inverse` exactly (Δ=0); the torque solve matches an independent
  MuJoCo 3.2.6 + SciPy bounded-least-squares reference to `max|Δ| = 0.0013`.

## Files
- `biomech_inverse.py` — ctypes binding (the shared `bindings/python/biomech` is stale for 0.5.0).
- `export_inverse_targets.py` — the v3 exporter.
- `eval_v3.py` — acceptance eval (prints the pass table).
- `validate_v3.py` — ABI-0.5.0 solve validation vs MuJoCo.
- `diag_length.py` — flexion-direction verification via tendon shortening.
- `diag_crosscheck.py` — inverse-solver validation vs MuJoCo + SciPy.

Diagnostics use dev-only `mujoco==3.2.6` / `numpy` / `scipy`.
