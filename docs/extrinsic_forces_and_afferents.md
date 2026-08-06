# Extrinsic forces, resting surfaces, and afferent firing — design & handoff

> **Implementation status (ABI minor 3).** Both features below are now IMPLEMENTED
> in the runtime, C ABI, manifest, packager, and Android JNI — the plan text is
> retained as the design record. What landed: the ABI bumped 0.2 → 0.3 with
> `bio_set_mocap_pose` / `bio_set_body_wrench` / `bio_set_gravity` /
> `bio_submit_fusimotor`, `BioConfig.fusimotor_mode`, and the size-gated
> `afferent_ia` field on `BioStateFrame`; `Simulator` stages mocap/xfrc/gravity and
> applies them before `mj_step`, drains a second fusimotor ring, and runs a
> post-step afferent extractor (`src/afferent/afferent_extractor.*`, now compiled
> into the core lib alongside `spindle.cpp`); the manifest gained `scene` and
> `afferent` sections; the packager injects a configurable scene block
> (`tools/model_packager/model_packager/scene.py`, `scene` key in
> `config/models.json`); save/restore blobs are `format_version` 2 (include
> mocap/xfrc). **Not yet done:** compile/behaviour verification on a MuJoCo machine
> (no local MuJoCo build), and per-muscle spindle recalibration (defaults are the
> untransferred hamstring fit). The C++ was g++-object-compiled against the vendor
> MuJoCo headers; Python packager tests (incl. new scene tests) pass.

Status: the **afferent firing model itself is implemented and unit-tested**
([src/afferent/spindle.hpp](../src/afferent/spindle.hpp),
[src/afferent/spindle.cpp](../src/afferent/spindle.cpp),
[tests/afferent/test_spindle.cpp](../tests/afferent/test_spindle.cpp), runs in the
MuJoCo-free CI gate). Everything else on this page is a **plan**: it is
MuJoCo-coupled, touches the real-time simulation thread, and cannot be
compile-verified without a MuJoCo build, so it is written up rather than landed.

Two features:

- **A. Extrinsic forces / gravity / resting surfaces** — let callers place a few
  anchored 3D primitives and apply external loads, so a passive hand rests and
  droops the way it would in a real setting instead of only moving when actively
  flexed.
- **B. Afferent (spindle) firing-rate estimates** — surface the Prochazka &
  Gorassini group-Ia estimates per muscle, gated on a fusimotor (efferent) input.

Both are additive ABI changes: bump `BIOMECH_ABI_VERSION_MINOR` (0.2 → 0.3),
append struct fields behind size checks, add new entry points. No existing field
moves.

---

## Background: what already works vs. what is missing

| Capability | Today | Gap |
|---|---|---|
| Gravity on the arm | Native — MuJoCo applies `<option gravity>` from the MJCF every `mj_step` | No runtime toggle / no per-object opt-out exposed |
| Contact against a surface | Native — contacts resolved every substep; per-site contact force already summarized in [state_extractor.cpp](../src/state/state_extractor.cpp#L74-L99) | No way to place/enable the surface at runtime; it must exist in the loaded model |
| Applying an arbitrary external force | Not exposed | Need an ABI hook writing `mjData.xfrc_applied` |
| Placing anchored objects | Not exposed | Need mocap bodies in the model + an ABI hook writing `mjData.mocap_pos/quat` |
| Spindle Ia firing | Model implemented & tested (`biomech::afferent`) | Not wired to `mjData` (fascicle length/velocity), the state frame, the manifest, or the JNI |

Key constraint: **`mjModel` is immutable after compile.** You cannot add a geom to a running model without `mjSpec` + `mj_recompile`, which reallocates `mjData` and breaks the lock-free triple-buffer. So the pattern is *pre-declare a pool of
primitives in the packaged model, then position / enable them at runtime* — never "instantiate a new shape on demand."

---

## Feature A — extrinsic forces, gravity, resting surfaces

### A.1 Model-side (packager)

Extend the packaged MJCF with an optional **scene** block, emitted by
[tools/model_packager](../tools/model_packager/model_packager/packager.py):

- A ground `<geom type="plane">` in `worldbody` (static — no joint, so it never
  falls and always collides).
- `N` **mocap primitive bodies** (`<body mocap="true">` each with one collidable
  geom: `box` / `sphere` / `capsule` / `plane`). Mocap bodies are driven
  kinematically by `mjData.mocap_pos/mocap_quat`; they collide and exert contact
  force but ignore dynamics — exactly "an anchored surface I position to match how
  the arm is resting, that does not fall."
- Optionally `M` **free-joint dynamic bodies** (`<freejoint/>`) for props that
  *should* fall under gravity.
- Contact must be allowed between the hand/digit geoms and the scene geoms
  (`contype`/`conaffinity`, or explicit `<pair>`), and probably excluded between
  scene primitives themselves.

The manifest gains a `scene` section listing each mocap body's name → index and
each dynamic body's name → id, so the ABI can address them without string lookups
(same "resolve once, publish in manifest" rule the actuators and sites follow).

"Experiences gravity or not" maps structurally:

- **No gravity, anchored, positionable** → mocap body (kinematic).
- **Gravity, free** → free-joint body.
- **No gravity but still dynamic** (rare) → `<body gravcomp="1">`.

`mjModel` is immutable, so the primitive *pool size* is fixed at package time.
Enabling/disabling a primitive at runtime = move it out of reach, or flip its
`contype`/`conaffinity` to 0 (writable on `mjModel` between steps under the sim
mutex). The heavier alternative — `mjSpec` recompile to add geometry truly on the
fly — is possible but requires tearing down and rebuilding `mjData` and the
mailbox; document it as out of scope for the real-time path.

### A.2 ABI additions ([include/biomech/biomech_api.h](../include/biomech/biomech_api.h))

```c
/* Place a kinematically-anchored scene primitive (mocap body). World frame.
 * `mocap_index` is from the manifest "scene.mocap" list. Applied at the next
 * step boundary; persists until changed. */
BIOMECH_API int bio_set_mocap_pose(BioHandle* h, uint32_t mocap_index,
                                   const double pos[3], const double quat_wxyz[4]);

/* Apply a persistent external wrench to a body (world frame). All-zero clears it.
 * The general extrinsic-force hook: a resting-surface reaction, a custom gravity
 * vector on the hand, or a load on a digit. `body_index` from manifest "bodies". */
BIOMECH_API int bio_set_body_wrench(BioHandle* h, uint32_t body_index,
                                    const double force[3], const double torque[3]);

/* Optional: override the global gravity vector (m/s^2). */
BIOMECH_API int bio_set_gravity(BioHandle* h, const double gravity[3]);
```

### A.3 Runtime plumbing ([runtime.cpp](../src/runtime/runtime.cpp) / [simulator.cpp](../src/simulation/simulator.cpp))

These are low-rate control-plane operations, not per-frame real-time input, so
they follow the **reset/save/restore discipline, not the lock-free ring**: take
`sim_mutex_` briefly and stage the change into a pending buffer that the sim
thread applies at the next step boundary (or write directly while the mutex is
held between frames). Do **not** route them through the SPSC activation ring.

In `Simulator::run_frame`, before `mj_step`:

- copy staged mocap poses into `d_->mocap_pos` / `d_->mocap_quat`;
- copy staged wrenches into `d_->xfrc_applied[6*bodyid ...]` (world frame; MuJoCo
  does **not** auto-clear `xfrc_applied`, so a held load persists correctly — and
  a cleared one must be explicitly zeroed);
- `bio_set_gravity` writes `m_->opt.gravity` (model field, safe to mutate between
  steps under the mutex).

**Serialization caveat:** `bio_save_state` uses `mjSTATE_INTEGRATION`
([simulator.cpp:223](../src/simulation/simulator.cpp#L223)), which covers
qpos/qvel/act/time but **not** `mocap_pos/quat` or `xfrc_applied`. For
deterministic replay that includes scene placement and applied loads, either
extend the blob to also capture mocap + xfrc (append after the integration state,
bump `format_version`) or document that scene state is caller-managed and must be
re-applied after `bio_restore_state`.

### A.4 Android JNI ([biomech_jni.cpp](../android/biomech-runtime/src/main/cpp/biomech_jni.cpp))

Add native methods mirroring the three entry points and Kotlin wrappers in
[BiomechRuntime.kt](../android/biomech-runtime/src/main/kotlin/com/biomech/runtime/BiomechRuntime.kt).
No new marshalling shapes — small double arrays, same style as the existing state
copy-out.

---

## Feature B — wiring the afferent model into the runtime

The math is done and tested. What remains is feeding it real fascicle
length/velocity, choosing a fusimotor source, and publishing the result.

### B.1 Per-muscle parameters & drive source ([model.cpp](../src/simulation/model.cpp))

- Identify muscle actuators (`mjModel.actuator_gaintype == mjGAIN_MUSCLE`, or the
  muscle plugin) among the resolved channels.
- Read each muscle's optimal fibre length `L0` and operating range from
  `actuator_gainprm` / `actuator_lengthrange` to build a per-muscle
  `afferent::SpindleParams`, and pick a reference length `l_ref` (resting fibre
  length) so the length term is zero at rest.
- **Drive signals:** the spindle sits in the muscle belly, so the correct inputs
  are `mjData.actuator_length` and `mjData.actuator_velocity` (fibre-ish), *not*
  the tendon `ten_length`/`ten_velocity` the state frame currently emits. Add
  `actuator_length`/`actuator_velocity` to the extraction path (either as new
  state-frame arrays or consumed internally by the afferent extractor).

> Calibration note: the default `SpindleParams` reproduce Prochazka & Gorassini's
> **hamstring** fit (mm, mm/s). For an arbitrary arm model, either express length
> in normalized fibre length `L/L0` and rescale `k_v`/`k_l`, or fit per-muscle
> coefficients. Do not assume the hamstring constants transfer unchanged.

### B.2 Fusimotor (efferent) input — the "enable" gate

The afferent estimate is meaningless without fusimotor state (this is why
`FusimotorMode::kDisabled` exists and returns NaN). Add:

```c
typedef enum BioFusimotorMode {
    BIO_FUSIMOTOR_OFF         = 0, /* afferent block disabled (NaN / omitted)   */
    BIO_FUSIMOTOR_STATIC_BIAS = 1, /* fixed static bias only                    */
    BIO_FUSIMOTOR_FROM_ALPHA  = 2, /* dynamic term derived from ctrl/excitation */
    BIO_FUSIMOTOR_EXPLICIT    = 3  /* caller supplies per-muscle gamma          */
} BioFusimotorMode;

/* Config: add a BioFusimotorMode field (in reserved[]) to BioConfig. */

/* Optional per-frame gamma drive, one value per spindle muscle. Mirrors
 * bio_submit_activation (lock-free ring). Required for BIO_FUSIMOTOR_EXPLICIT. */
BIOMECH_API int bio_submit_fusimotor(BioHandle* h, const float* gamma, uint32_t count);
```

- `FROM_ALPHA` maps the α-excitation already flowing into
  `bio_submit_activation` to the linked-EMG term (`SpindleInput.emg`), reproducing
  the paper's `+15·EMG` component — no new input stream needed.
- `EXPLICIT` uses a second lock-free ring identical in shape to the activation
  ring.
- `OFF` leaves the afferent output absent / NaN and flagged unavailable.

### B.3 Output ([state_extractor.cpp](../src/state/state_extractor.cpp), ABI, manifest)

- Append to `BioStateFrame` (size-gated): `const double* afferent_ia; uint32_t
  afferent_ia_count;` — one Ia rate per spindle muscle, NaN where disabled.
- New afferent-extraction step (own file, e.g. `src/afferent/afferent_extractor`)
  builds `SpindleInput` per muscle from actuator length/velocity + fusimotor and
  calls `afferent::ia_rate`. Keep it out of the hot `mj_step` loop — it is a
  post-step read like the site/contact extraction.
- Manifest publishes the spindle muscle list, per-muscle params, and the active
  fusimotor mode.
- **CMake:** at this point add `afferent/spindle.cpp` to the core `biomech`
  library in [src/CMakeLists.txt](../src/CMakeLists.txt) (today it is only in
  `biomech_portable`, matching the other MuJoCo-free helpers, because nothing in
  the core lib calls it yet).

### B.4 Android JNI

Add `afferent_ia` to the state copy-out and
[BiomechState.kt](../android/biomech-runtime/src/main/kotlin/com/biomech/runtime/BiomechState.kt),
plus a `submitFusimotor` wrapper.

---

## Suggested landing order

1. **A.1 + A.2 + A.3** — scene primitives + `xfrc`/mocap/gravity hooks. Highest
   immediate value: makes passive resting/drooping against a placed surface work.
   Verify on a MuJoCo-capable machine with a packaged arm model.
2. **B.1 + B.3 (`STATIC_BIAS`, `FROM_ALPHA`)** — afferent output driven from
   length/velocity + α-excitation, no new input stream.
3. **B.2 `EXPLICIT` + `bio_submit_fusimotor`** — full closed-loop fusimotor input.
4. **A.4 / B.4** — Android surface for both.
5. Serialization extension for mocap/xfrc (A.3 caveat) if scene state must survive
   save/restore.

## The Prochazka & Gorassini (1998) model, as implemented

`biomech::afferent::ia_rate` computes (their Model F, Fig. 3F / Fig. 7):

```
Ia = k_v · rect(v)^p_v  +  k_l · (L − L_ref)  +  drive        [imp/s]
drive = bias · γ            (+ k_emg · EMG   in kLinkedEmg mode)
```

- Velocity term is a **power law**, exponent ~0.5–0.6 — firing ≈ proportional to
  √(stretch velocity); dominant during fast movement (Model E, r² = 0.94).
- Length term (`k_l`) is what makes the model "more generally valid at low muscle
  velocities (see Fig. 7)" — i.e. the resting / slowly-drooping regime this work
  targets, where the velocity term vanishes.
- `bias` (default 82 imp/s) is static fusimotor bias; `k_emg·EMG` is the
  α-linked dynamic fusimotor component (Fig. 2).
- Velocity is rectified (stretch-only) and the rate is floored at 0: spindles fall
  silent during rapid shortening or with no fusimotor drive, never negative.

Defaults reproduce the paper's hamstring fit (`4.3·v^0.6 + 2·(L−L_ref) + 82`, mm
and mm/s). See the unit test for the verified properties.
