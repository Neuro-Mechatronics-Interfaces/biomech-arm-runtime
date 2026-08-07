# biomech_inverse_targets exporter (schema v2, rate-aware)

Generates `biomech_inverse_targets.json` — a subject-independent table of
physically-derived muscle-activation targets — by running the ABI-0.4.0 inverse
solver (`bio_inverse_activation`) of a real MuJoCo build of biomech-runtime
offline. The MyoHID app aligns these to EMG channels **by actuator name** and
regresses EMG → muscle activation against them. Because the table depends only on
the model, one file per model serves every wearer.

## Run

```
python export_inverse_targets.py --model  models/packaged/myoHand/model/model.xml --dll build/windows-prebuilt-release-msvc/bin/biomech.dll --out C:/MyRepos/Python/Mudra/android/MyoHID/app/src/main/assets/biomech/inverse_targets/biomech_inverse_targets.json --assets android/MyoHID/app/src/main/assets/biomech_inverse_targets.json
```

The exporter needs only the biomech DLL via `ctypes` (see `biomech_inverse.py`) —
no MuJoCo/NumPy. It confirms `bio_abi_version() == 0x000400` at start. `mujoco.dll`
must sit next to `biomech.dll` (the standard build layout).

Prerequisite: a real MuJoCo **build** of biomech-runtime (not just a syntax
compile). The committed `build/windows-prebuilt-release-msvc/bin/biomech.dll`
(build string `biomech 0.4.0`) is such a build and is what this table was
produced with.

---

## Official v2 schema (for the app parser)

```jsonc
{
  "schema_version": 2,                 // integer, == 2
  "model_id": "myoHand",               // string
  "levels": [0.0, 0.25, 0.5, 0.75, 1.0],   // posture fraction along the movement
  "rates":  [-2.0, -1.0, 0.0, 1.0, 2.0],   // signed d(level)/dt, level-units/sec; 0 = quasi-static hold
  "channels": ["ECRL", "ECRB", ...],   // nu actuator names; app aligns BY NAME (order is free)
  "rest": [ /* nu floats in [0,1] */ ],// neutral posture (qpos0), quasi-static, gravity+passive loaded
  "movements": {
    // EXACTLY these 14 keys:
    // thumb_flex, thumb_ext, index_flex, index_ext, middle_flex, middle_ext,
    // ring_flex, ring_ext, little_flex, little_ext,
    // wrist_flex, wrist_ext, wrist_radial, wrist_ulnar
    "index_flex": [                    // 3-D: [level][rate][channel]
      [ [ /*L0,R0: nu floats*/ ], [ /*L0,R1*/ ], [ /*L0,R2*/ ], [ /*L0,R3*/ ], [ /*L0,R4*/ ] ],
      [ [ /*L1,R0*/ ], ... ],          // one inner row per rate
      /* ... one block per level ... */
    ]
    /* ... 13 more movements ... */
  }
}
```

### Shape contract (what the parser must enforce)
- `movements[m]` has length `len(levels)`.
- `movements[m][i]` has length `len(rates)`.
- `movements[m][i][j]` has length `len(channels)` (== `nu`); every value ∈ `[0,1]`.
- `rest` has length `len(channels)`.
- Indexing is `movements[movement][level_index][rate_index][channel_index]`, with
  `level_index`/`rate_index` into the top-level `levels`/`rates` arrays and
  `channel_index` into `channels`.

### Difference from v1 (what changed for the parser)
- New top-level `rates` array.
- `movements[m]` gains a middle **rate** axis: it is now `[level][rate][channel]`
  (3-D) instead of v1's `[level][channel]` (2-D).
- `rest`, `channels`, `levels`, `model_id` are unchanged in meaning. `rest` is the
  `rate = 0`, `level = 0` quasi-static neutral hold.
- v1's `[level][channel]` slice is recoverable as `movements[m][level][rate==0.0]`
  (the `rates.index(0.0)` column) if a v1-style consumer is still needed.

Values are deterministic (byte-identical across runs): sorted movement keys, fixed
6-dp float formatting, no timestamps.

---

## Movement → joint mapping (lives here; the app is joint-agnostic)

For each movement, from the rest pose (qpos0 — **all-zero** for myoHand; no
keyframe), each addressed single-DOF joint is driven:

```
qpos_j(level) = level * posture_excursion_j        # absolute joint coordinate
qvel_j(rate)  = rate  * velocity_excursion_j        # constant-rate solve => qacc = 0
```

`posture_excursion_j` is the joint's signed displacement at `level = 1` (toward the
movement's posture end); `velocity_excursion_j` is the joint velocity at `rate = 1`.

### Directions are empirically verified, not guessed
`diag_length.py` perturbs each joint and checks which tendon **shortens** (the
agonist shortens during its movement). Findings a name/ROM reading gets wrong:
- **wrist "deviation": `+qpos` = RADIAL** (radial deviators FCR/ECRL shorten),
  despite the larger positive ROM suggesting ulnar.
- **the thumb is sign-inconsistent across its own joints**: `cmc_flexion +`=flexion,
  but `mp_flexion +` and `ip_flexion +` = **extension** (FPL lengthens there).

| movement | joints (posture end → velocity dir) |
|---|---|
| thumb_flex | cmc_flexion→flex, mp_flexion→flex(−end), ip_flexion→flex(−end); vel = posture dir |
| thumb_ext  | cmc_flexion→ext(−end), mp_flexion→ext(+end), ip_flexion→ext(+end); vel = posture dir |
| index/middle/ring/little_flex | mcp/pm/md flexion → +end (flexion); vel toward flexion |
| index/middle/ring/little_ext  | **flexed baseline**: posture → +end (flexion), **vel toward extension (−)** |
| wrist_flex | flexion → +end; vel toward flexion |
| wrist_ext  | flexion → −end; vel toward extension |
| wrist_radial | deviation → +end (radial); vel toward radial |
| wrist_ulnar  | deviation → −end (ulnar); vel toward ulnar |

### Why the rate axis exists (v1 finding)
A pure quasi-static hold of myoHand barely loads the digits (total required
generalized force ‖qfrc_inverse‖ ≈ 0.17 N·m at qpos0) and the held postures sit
near their **passive** equilibrium, so holding them needs ≈ 0 active agonist force.
A v1 quasi-static-only table therefore recruits the expected agonist in **1 of 14**
movements, with 4 finger-extension movements degenerate (rest already sits at the
finger extension limit). Adding a signed **rate** = d(level)/dt drives `qvel`, so
the agonists must fire against joint damping + the muscle force-velocity curve,
with the correct sign (rate > 0 → flexors, rate < 0 → extensors). rate = 0 recovers
the quasi-static hold.

### Finger extension: flexed-baseline convention
myoHand's rest is at the finger extension limit, so pure extension has no posture
room. Finger-extension movements instead anchor the posture **flexed**
(`posture_excursion = +flexion range`) and point the velocity toward **extension**
(`velocity_excursion` negative). This yields EDC/EIP-dominant, correct-sign
extensor targets. Accepted consequence: for a finger, `*_ext[L][+rate]` equals
`*_flex[L][−rate]` — the flex/ext pair shares its DOF axis.

---

## Acceptance / quality notes

- **Solver validated.** The C-ABI inverse (`bio_inverse_activation`, never before
  behavior-run) was cross-checked against an independent MuJoCo 3.2.6 + SciPy
  bounded-least-squares reference on the same A/b (`diag_crosscheck.py`): they agree
  to `max|Δ| = 0.0013`. No solver bug.
- **Agonist recruitment (`eval_v2.py`).** All **14/14** movements recruit an
  anatomically-expected agonist within the top-4 of the rate-induced response
  (`cell[level=0.75, rate=+2] − cell[·, rate=0]`). Strong/clear: index_flex
  (FDP2 +0.72), index_ext (EDC2/EIP ≈ +0.99), little_flex (FDP5 +0.99), middle_ext
  (EDC3 +0.93), thumb_flex (FPL +0.12), thumb_ext (EPL +0.16). **Weaker / muddier
  (documented, not blocking):** wrist movements — the wrist muscles are strong so
  the velocity term is small relative to the baseline; `wrist_radial` still shows
  APL (a thumb muscle) leading with ECRL only +0.04, and `wrist_ext` shows the
  index-extensor EDC2 leading via cross-coupling. Interossei/lumbricals (UI_UB,
  LU_RB, RI) co-lead several finger movements (they are genuine MCP flexors / IP
  extensors, so their presence is anatomically correct, not an error).
- **Rest baseline.** `rest` is not "small": EDC2 ≈ 0.60, sum ≈ 1.27. This is the
  real active force to hold the fingers straight at qpos0 against net passive flexor
  pull. The same baseline appears in every cell whose joints are not the ones being
  moved (the non-moving joints are held at qpos0), so movements that do not involve
  the index still carry an EDC2 offset. If the fitter wants the pure movement
  response it should use the rate-induced or per-movement delta rather than the raw
  vector. (Removing this baseline would be a further modeling change — not done.)
- **INFEASIBLE flag.** All 351 solves return `BIO_ERR_INFEASIBLE` (best-effort
  activation still written, never a silent clamp). The residual is a mild
  ~1.6 %-of-‖b‖ amount localized to `mp_flexion` (a small thumb-MP under-actuation
  present at every posture, since the thumb sits at qpos0 in most cells) plus, at
  the fast rates, genuine force-velocity saturation. **62 cells** saturate ≥ 1
  channel at 1.0 (fast |rate| = 2). These are physically meaningful, not solver
  failures.

## Non-goals honored
- The exporter does not touch the runtime hot path — `bio_inverse_activation` is a
  control-plane call on a scratch mjData.
- The movement→joint mapping lives entirely in this tool; the app stays
  joint-agnostic and aligns by actuator name.

## Files
- `biomech_inverse.py` — minimal, correct ctypes binding (the shared
  `bindings/python/biomech` is stale for ABI 0.4.0; see the module docstring).
- `export_inverse_targets.py` — the exporter.
- `eval_v2.py` — agonist-recruitment acceptance check (needs `mujoco`, `numpy`).
- `diag_length.py` — flexion-direction verification via tendon shortening (needs
  `mujoco`).
- `diag_crosscheck.py` — C-ABI-vs-reference validation (needs `mujoco`, `scipy`).

Diagnostics (`eval_v2`, `diag_*`) use dev-only `mujoco==3.2.6` + `numpy` + `scipy`;
the exporter itself does not.
