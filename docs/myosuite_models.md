# MyoSuite model progression (Phase 3)

This document records the pinned MyoSuite dependency, the four-model progression
(`myoElbow → myoHand → myoArmNoHandMuscles → myoArm`), their verified dimensions,
the real-time timing policy, activation semantics, the state schema, and the
benchmark results. It is the reproducibility reference for the biomechanical
runtime.

For the current hand-focused entry point, API contract, and validation gaps, see [primary_model.md](primary_model.md) and [native_api.md](native_api.md). The benchmark tables below are historical measurements, not new Android or sleeve validation results.

## Pinned dependencies

| Component | Version / commit | Notes |
| --- | --- | --- |
| MuJoCo | **3.2.6** (prebuilt Windows x86-64) | runtime + `model_probe` + `.mjb`; SHA-pinned in `versions.lock` |
| MyoSuite | **`94300995076b20ed6a8cfc65794c54bc997a0697`** | `github.com/MyoHub/myosuite`; source of models only, never a runtime dep |
| SimHive / `myo_sim` | **`33f3ded946f55adbdcf963c99999587aadaf975f`** | `github.com/MyoHub/myo_sim`; the only submodule the packager needs |

MyoSuite's other submodules (`MPL_sim`, `YCB_sim`, `object_sim`, `furniture_sim`)
are **not** initialized — they carry manipulation-task objects (dice, pens,
furniture) that the neutral anatomical entries do not reference. Their commit
hashes are recorded in `versions.lock` for provenance.

MyoSuite XML headers declare authorship against "MuJoCoV3.2.4"; MuJoCo **3.2.6**
loads, compiles (`.mjb`), forward-solves, and steps every model in the
progression with **zero MuJoCo warnings** and finite state, so no engine change
or model patch is required (see Phase 3D below).

## Acquisition (deterministic bootstrap)

MyoSuite is vendored, not pip-installed, so packaging is reproducible and no
global environment is mutated. From a shell with `git` available:

```powershell
pwsh tools/bootstrap/fetch_myosuite.ps1
$env:MYOSUITE_ROOT = "$PWD\vendor\myosuite"
```

The script blob-filters the clone, checks out the pinned MyoSuite commit,
initializes **only** the `myo_sim` submodule at its pinned commit, and verifies
both HEADs. `vendor/myosuite/` is git-ignored.

## Alias table

`tools/model_packager/config/models.json` maps each alias to an entry XML
relative to `$MYOSUITE_ROOT`. Verified against the pinned tree:

| Alias | Entry (relative to `MYOSUITE_ROOT`) | Status |
| --- | --- | --- |
| `myoElbow` | `myosuite/simhive/myo_sim/elbow/myoelbow_1dof6muscles.xml` | exists, neutral |
| `myoHand` | `myosuite/simhive/myo_sim/hand/myohand.xml` | exists, neutral (no object) |
| `myoArm` | `myosuite/simhive/myo_sim/arm/myoarm.xml` | exists, full right arm+hand |
| `myoArmNoHandMuscles` | *(no standalone XML — see below)* | mjSpec-derived; points at `myoarm.xml` base |

### `myoArmNoHandMuscles` is a runtime edit, not a file

MyoSuite exposes **no** `myoarm_nohandmuscles.xml`. The "no hand muscles" variant
is produced at runtime by MyoSuite's mjSpec model editor
(`myosuite/envs/myo/myoedits/__init__.py`: `edit_fn_arm_reaching`), which detaches
the five digit chains (`firstmc…fifthmc`) and their muscles/joints from
`myoarm.xml`, then re-adds simplified digit bodies (mesh-only, no actuation) plus
an `IFtip` site. Producing a self-contained static XML for it requires the MuJoCo
Python bindings and the MyoSuite env stack (mjSpec `spec.to_xml()`), which this
packaging pipeline (static-MJCF, no Python-MuJoCo) does not run. The alias
therefore points at the full `myoarm.xml` base and is documented as such; a
package built from it is the **full** arm unless the mjSpec reduction is applied
first. Its validated superset (`myoArm`) already exercises the same compatibility,
mapping, and timing paths, so the reduced variant is not a blocker.

## Verified model dimensions (MuJoCo 3.2.6)

| Alias | nq | nv | nu | na | muscles | nbody | njnt | ntendon | ngeom | nsite | nmesh | deps | timestep | substeps | package hash (prefix) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `myoElbow` | 1 | 1 | 6 | 6 | 6 | 5 | 1 | 6 | 38 | 39 | 39 | 46 | 0.002 | 5 | `9fc81854…` |
| `myoHand` | 23 | 23 | 39 | 39 | 39 | 39 | 23 | 39 | 99 | 328 | 36 | 43 | 0.002 | 5 | `5a512a8b…` |
| `myoArm` | 38 | 38 | 63 | 63 | 63 | 40 | 38 | 67 | 161 | 507 | 46 | 43 | 0.002 | 5 | `0aa3ec90…` |

All three: **0 MuJoCo warnings**, finite after `mj_forward` + zero-control steps,
`.mjb` round-trips with matching `nq/nv/nu/na`, and byte-reproducible package hash
across two builds. Every actuator is a MuJoCo muscle (gain/bias type = muscle,
dyntype = muscle); there are **no non-muscle control channels** to exclude.

The table describes neutral anatomical entries. Current `myoArm` packaging also injects `rest_surface` and free-joint `prop_ball` from `config/models.json`: the inspected package has **nq=45, nv=44, nbody=42, njnt=39, ngeom=163**, while nu/na remain 63. Query each generated manifest rather than assuming the historical counts.

## Timing policy (Phase 3G): interval-driven substeps

The activation/state cadence — the **wall period** of one frame and the amount of
**simulated time** advanced per frame — is the *activation interval*, nominally
**10 ms (100 Hz)**. The number of physics substeps is **derived**, not fixed:

```
substeps ≈ activation_interval / model_timestep
```

so a 2 ms model runs 5 substeps and a 5 ms model runs 2 — both advancing ~10 ms of
sim time per 10 ms frame. This replaces the previous fixed "5 substeps" policy,
which advanced 25 ms per frame on the 5 ms `arm26` model.

- Non-integer ratios (e.g. a 3 ms timestep → 3.33 substeps) are handled by a
  **drift-free accumulator** (`src/simulation/substep_scheduler.hpp`): each frame
  it takes `round(frames·interval/timestep) − steps_so_far` steps, keeping
  cumulative sim time locked to the nominal timeline within half a timestep
  forever. Unit-tested for 1/2/2.5/5 ms (exact) and 3 ms/0.7 ms (inexact, bounded
  drift) via the `substep_scheduler` ctest.
- `activation_interval_s` is a `BioConfig` field (0 → default 0.010; the legacy
  `substeps_per_frame` is still honored for backward compatibility when the
  interval is 0). The runtime rejects `timestep > interval` with
  `BIO_ERR_INVALID_ARGUMENT`.
- The manifest now reports `activation_interval_s`, the derived
  `substeps_per_frame`, and `substeps_exact`.

**Verification:** for every packaged model the benchmark measures
`sim_ms/frame = 10.0000` exactly (elbow 5×2 ms, arm26 2×5 ms), and long runs show
no substep-accumulator drift.

The sim thread runs at `THREAD_PRIORITY_TIME_CRITICAL`; `wait_until` sleeps
coarsely then spins the final ~2 ms to hit each deadline. Offline/replay callers
may still step faster than real time (the packaged models and `.mjb` impose no
wall-clock coupling of their own).

## Activation semantics (Phase 3E)

- Excitation is **normalized muscle activation/excitation**, `ctrl` in the
  actuator's `ctrlrange` (`[0.001, 1]` for the elbow, `[0, 1]` for hand/arm).
- Each muscle has activation dynamics (`dyntype = muscle`) with an internal
  activation state (`act`, one per muscle, `na = nu` here). Time constants are
  τ_act = 0.010 s, τ_deact = 0.040 s across these models.
- `ctrl` is **neural excitation**, not direct force; force develops through the
  muscle activation + force-length/-velocity model.
- Channel ordering and limits are exposed in the manifest
  (`activation_channels[]`) and are the authoritative EMG interface contract. The
  runtime never infers muscle anatomy from names.
- Print the channel table for any model with
  `biomech_physcheck <model> ` (the "Activation channels" section), or read
  `manifest/model_manifest.json`.

## Active biomechanical validation (Phase 3F)

`tools/model_probe/physcheck.cpp` → `biomech_physcheck.exe` is a native,
single-threaded **lockstep** validator (deterministic, unlike the wall-clock
runtime). It runs eight categories: neutral-state finiteness + joint-range,
per-muscle pulse (activation response + finite/nontrivial force + no divergence),
optional named agonist/antagonist directional tests, antagonist co-contraction
stability, passive relaxation (bounded energy), joint-limit robustness (finite, no
warnings), **bit-exact** save/restore replay, and index consistency.

```powershell
# Elbow, with the verified flexor/extensor pair:
biomech_physcheck models/packaged/myoElbow/model/model.xml `
    --agonist BIClong --antagonist TRIlong --joint r_elbow_flex --verbose
```

Results: **all models pass (13/13; elbow 14/14 with the named pair)**. Verified
biomechanics — BIClong flexes `r_elbow_flex` by +1.78 rad (correct flexor sign);
peak muscle forces 231–285 N (elbow), up to ~750 N (arm); co-contraction stable;
passive poses damp (max|qvel| falls); save/restore replay Δqpos = 0. The elbow run
is registered as the `physcheck_myoElbow` ctest (conditional on the package
existing). A single arm muscle (`LAT1`) produces ~0 N at the neutral pose because
it sits outside its active force-length range there — reported, not failed.

## State output (Phase 3I)

The C ABI `BioStateFrame` already exposes the full online-EMG baseline; no ABI
extension was required:

| Requirement | Field |
| --- | --- |
| activation sequence / source ts / applied ts / sim ts / input age | `applied_sequence`, `input_source_time_ns`, `applied_wall_ns`, `sim_time_ns`/`_s`, `input_age_ns` |
| qpos / qvel / qacc (optional) | `qpos`, `qvel`, `qacc` (when `emit_qacc`) |
| control excitation / activation state | `ctrl`, `act` |
| actuator force / generalized actuator force | `actuator_force`, `qfrc_actuator` |
| tendon length / velocity | `ten_length`, `ten_velocity` |
| site pose / Cartesian velocity | `site_pose` (7·nsite), `site_vel` (6·nsite) |
| contact-force summary / sensors | `contact_force` (3·nsite), `sensordata` |
| warnings / dropped / deadline-miss | `numerical_warning_count`, `dropped_input_count`, `deadline_miss_count`, `output_overrun_count` |

Every site's pose/velocity is exposed, with an index→name map in the manifest
(`sites[]`), so any named landmark is available by lookup. **Recommended default
named outputs** (present in the pinned models):

- Fingertips (hand + arm): `THtip`, `IFtip`, `MFtip`, `RFtip`, `LFtip`.
- Arm landmarks: `R.Shoulder_marker`, `R.Elbow.Lateral_marker`,
  `R.Elbow.Medial_marker`, `R.Ulna_marker`, `R.Radius_marker`, `R.Forearm_marker`.
- There is no literal `wrist`/`palm` site; use `R.Radius_marker`/`R.Ulna_marker`
  for the wrist and the hand-root body for the palm.

The arm landmarks above are not present in every hand package: the inspected `myoHand` profile resolves only the five fingertips and records missing radius/ulna marker sites. Resolve the actual package profile. Existing body candidates are retained together (`lunate`, `firstmc`, `radius` in the inspected packages); select/calibrate a palm frame explicitly rather than assuming that the first valid candidate is the unique palm.

Note the state size scales with `nsite` (arm: 507 sites → `site_pose` is 3549
doubles/frame). The data is already present and cheap enough that all four models
hold the 10 ms budget.

### Curated output profiles (metadata)

The recommended subset above is now declared as package metadata: an
`online_emg_default` **output profile** in `config/models.json` for `myoHand` and
`myoArm`. At packaging time each configured site/body name is validated against
the real model (drop+warn on absent by default, error under `--strict-names`) and
the resolved profile is embedded in `manifest/model_manifest.json` under
`output_profiles`. The hand-root **body** (for palm pose / camera tracking) is
given as an ordered candidate list because the models name it differently; the
packager retains all existing candidates and reports missing names. The consumer must select and calibrate its palm frame. A MuJoCo-free consumer resolves the profile's
names to dense indices once and copies only the subset per frame — the full state
API is unchanged. See [`viewer_replay.md`](viewer_replay.md) and
[`state_fields.md`](state_fields.md).

## Benchmarks (Phase 3H)

Headless, physics + state extraction, 10 ms cadence. Measured on a **loaded**
developer machine (concurrent IDE/agent/MCP), which dominates the deadline-miss
rate; a quiet run drops misses to ~1 % (measured 4/300).

| Model | p50 | p95 | p99 | max | sim_ms/frame | RTF | non-finite |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `myoElbow` | 10.000 | 10.03 | 10.14 | 11.4 | **10.0000** | ~0.97 | 0 |
| `myoHand` | 10.000 | 10.00 | 10.10 | 11.5 | **10.0000** | ~0.97 | 0 |
| `myoArm` (60 s) | 10.000 | 10.01 | 10.26 | 12.0 | **10.0000** | ~0.97 | 0 |

`sim_ms/frame = 10.0000` for every model confirms the timing fix. The full
63-muscle / 507-site arm times almost identically to the 1-DoF elbow, so physics
sits well within the 10 ms budget and the ~3 % real-time shortfall is scheduling
jitter under load (the loop does not burst to catch up — an intentional soft-RT
choice). No model produced a non-finite state.

## Reproducibility recipe

```powershell
# 1. Dependencies
pwsh tools/bootstrap/fetch_mujoco.ps1
pwsh tools/bootstrap/fetch_myosuite.ps1
$env:MYOSUITE_ROOT = "$PWD\vendor\myosuite"

# 2. Build (from an x64 VS dev environment)
cmake --preset windows-prebuilt-release-msvc
cmake --build --preset windows-prebuilt-release-msvc
$env:PATH = "$PWD\build\windows-prebuilt-release-msvc\bin;$env:PATH"

# 3. Package + validate each model
foreach ($m in "myoElbow","myoHand","myoArm") {
  python tools/model_packager/package_model.py --model $m `
    --source-root $env:MYOSUITE_ROOT --output models/packaged/$m --emit-mjb --force
  biomech_physcheck models/packaged/$m/model/model.xml
  biomech_benchmark --model-package models/packaged/$m --seconds 10
}

# 4. Tests
python -m pytest tests/model_packager -q          # 27 passed
ctest --test-dir build/windows-prebuilt-release-msvc --output-on-failure
```

## Known limitations / next steps

- `myoArmNoHandMuscles` static generation (mjSpec `edit_fn_arm_reaching`) is not
  run here; the alias packages the full arm base. Generating it needs MuJoCo
  Python + MyoSuite env.
- Rendering and replay are implemented; see [viewer_replay.md](viewer_replay.md).
- Named-site profiles are implemented as package metadata and consumed by Android JNI. The C state continues to expose all sites.
- Physics-only vs physics+extraction cost split is not separately instrumented;
  the combined per-frame cost is comfortably within budget for all models.
