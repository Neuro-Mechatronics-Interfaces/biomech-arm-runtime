# URDF exporter and MATLAB integration plan

Status: initial implementation complete; this document remains the design and
review record.

Implemented artifacts are under `tools/urdf_exporter/`: a compiled-model URDF
exporter, deterministic report/mesh output, a Windows MATLAB MEX gateway, and
a host-native worker process. The reviewed decisions below are applied.

## Feasibility conclusion

An exporter for the rigid-body portion of `myoHand` is feasible. The repository
already has the relevant source-of-truth assets and a MuJoCo-backed model
validation path. The exporter should load the compiled, packaged MuJoCo model
and emit a URDF rigid-body tree rather than attempt to translate raw MJCF text
with string substitutions.

The result will be suitable for MATLAB Robotics System Toolbox workflows that
need links, joints, inertials, visual meshes, collision geometry, and forward or
rigid-body dynamics. URDF is not a lossless representation of this model. It
cannot represent the MyoSuite muscle actuators, activation dynamics, tendons,
spatial tendon wrapping, tendon sensors, MuJoCo contacts/solvers, or the full
MuJoCo constraint model. The exported robot must therefore be labelled as a
rigid-body approximation, not as an equivalent muscle simulation.

The existing Android JNI/AAR is not a direct MATLAB integration target. The
JNI bridge is an Android-specific Kotlin/native boundary, the native artifact is
packaged for `arm64-v8a`, and the public Kotlin runtime depends on Android asset
and lifecycle types. MATLAB desktop Java interop can call ordinary JVM classes,
but it does not turn an Android AAR and Android `.so` into a desktop MATLAB
library. The supported integration direction should be:

1. Import the exported URDF with MATLAB `importrobot` into a `rigidBodyTree`.
2. For native biomechanical simulation, call the existing desktop C ABI through
   a MATLAB interface or a small MEX/shim layer built for the MATLAB host.
3. Keep the Android AAR/JNI path for Android applications, where the Kotlin API
   calls the same native C ABI.

The URDF model and the native runtime can be used in one MATLAB workflow, but
they remain two representations: the URDF is the MATLAB rigid-body model and
the C ABI is the MuJoCo muscle/runtime model.

## Proposed scope

### Initial deliverable: `myoHand` rigid-body URDF

- Add a command-line exporter under this directory.
- Accept a packaged model directory as the preferred input, with an explicit
  option for a packaged `model.xml` when needed.
- Load the model with the pinned MuJoCo version so compiler defaults, includes,
  mesh transforms, body inertials, joint frames, and resolved dimensions come
  from `mjModel`.
- Emit one URDF link for each relevant MuJoCo body and one URDF joint for each
  supported parent-child connection.
- Preserve stable model/body/joint names where URDF naming rules permit; emit a
  deterministic name map for every renamed or synthesized element.
- Export SI-valued inertial data, visual meshes, supported collision primitives,
  joint axes, joint limits, and parent-child transforms.
- Copy or reference mesh assets in an output-local layout that MATLAB can find
  without ROS package resolution. Preserve source license/provenance files.
- Emit a conversion report containing source model/package identity, exporter
  version, counts, omitted MuJoCo features, name mappings, and warnings.
- Make output deterministic: stable ordering, stable numeric formatting, and no
  wall-clock fields unless explicitly requested.

### Export profiles

The first implementation should keep profile behavior explicit rather than
silently making one interpretation of the model:

- `matlab-rigid`: optimize for `importrobot`/`rigidBodyTree`; export supported
  visuals, inertials, collision geometry, limits, and a MATLAB-oriented report.
- `structural`: retain more source geometry and metadata where possible, while
  still documenting that URDF has no muscle/tendon semantics.

The default profile is `matlab-rigid`. A future profile may emit a companion
metadata file for the native runtime's actuator/channel manifest; that metadata
is not part of URDF.

## MuJoCo-to-URDF mapping decisions

### Rigid bodies and joints

- Use the compiled body tree as the hierarchy, including fixed links where a
  body has no movable joint but carries meaningful mass or geometry.
- Map hinge joints to `revolute` or `continuous` according to finite limits, and
  slide joints to `prismatic`.
- Detect free, ball, multi-DOF, and multiple-joints-per-body cases explicitly.
  Either split them into deterministic intermediary links where the mapping is
  mathematically valid or fail with an actionable report; never silently drop a
  degree of freedom.
- Define and document the frame convention and root-link policy. Validate each
  exported joint transform against MuJoCo body poses at the neutral pose and at
  several bounded non-neutral configurations.
- Convert MuJoCo principal-axis inertias into the URDF inertia tensor about the
  exported link inertial frame, including the inertial-frame rotation.

### Geometry

- Export mesh visuals using the compiled mesh asset and its body-local transform.
- Export primitive collision geometry when its transform and dimensions have a
  direct URDF representation.
- Unsupported collision geometry causes a hard failure. Ellipsoid collisions
  are represented by deterministic triangulated meshes because URDF has no
  ellipsoid primitive; the report records each such approximation. The output
  must not imply collision equivalence with MuJoCo.
- Normalize mesh paths and preserve units/scales so MATLAB's `MeshPath` lookup
  is deterministic.

### Deliberate non-mappings

The report must enumerate, at minimum, actuators/muscles, activation states,
tendons and wrapping, sensors, sites, equality constraints, contacts and
friction, damping/armature details that do not fit the selected URDF joint
model, keyframes, mocap/scene primitives, plugins, and MuJoCo solver settings.
For `myoHand`, the 39 muscle channels and tendon routing are runtime semantics,
not URDF joints or links.

## MATLAB integration plan

### URDF side

- Add a small MATLAB smoke-test script only after the exporter exists.
- Run `robot = importrobot(<urdf>)` and verify link/joint counts, limits, mesh
  discovery, and representative transforms.
- Compare representative neutral and bounded poses against MuJoCo's compiled
  body poses. Use tolerances and record coordinate/frame assumptions in the
  report.
- State the required MATLAB product explicitly: `importrobot` requires Robotics
  System Toolbox. A plain MATLAB installation can still consume the URDF as XML,
  but will not provide `rigidBodyTree` behavior.

### Native runtime side

Prefer a host-native MATLAB adapter over reusing Android JNI:

- Keep `include/biomech/biomech_api.h` as the ABI contract.
- Start with a thin MATLAB-facing MEX gateway that owns logical handles and
  converts `BioStateFrame`/manifest data to MATLAB-owned flat arrays.
- Expose model load, manifest/query, activation submission, deterministic stepping,
  state polling, and shutdown first. Add inverse/fit operations only after the
  basic ownership and error model is stable.
- Build the worker against the desktop runtime and the MEX gateway against the
  MATLAB host architecture. Do not link the Android `arm64-v8a` JNI library or
  the desktop MuJoCo DLL into the MATLAB process.
- If direct shared-library loading is evaluated, use only the C ABI and a
  MATLAB-compatible prototype/shim. The existing pointer-rich structs and
  borrowed buffers make a flat copying shim preferable to exposing raw pointers
  directly to MATLAB.

An alternative is a localhost process boundary (the existing server or a new
small bridge) using serialized arrays. This has higher latency but avoids MATLAB
process ABI, CRT, and library-loader issues and may be useful for long-running
interactive experiments.

### Android side

No MATLAB-specific Android JNI changes are proposed in the exporter milestone.
The AAR may continue to consume the packaged MuJoCo XML on Android. If a future
Android application needs a MATLAB-produced trajectory, exchange neutral data
such as qpos, activation, or recorded frames; do not treat URDF as a replacement
for the MuJoCo model used by the AAR.

## Validation performed

- Exported `myoHand`, `myoElbow`, and `arm26` on Windows with the pinned MuJoCo
  version. `myoArm` correctly fails on its configured free-joint `prop_ball`.
- Imported the `myoHand` URDF with MATLAB R2024b `importrobot`; all intended
  mesh paths resolved and MATLAB reported 61 bodies and 23 non-fixed joints.
- Repeated `myoHand` exports produced identical URDF and report hashes.
- The R2024b MEX smoke test passed manifest dimensions, activation submission,
  one deterministic step, state copying, and worker teardown.
- XML parent/child references and all generated mesh references were validated.

Remaining validation work for a later iteration:

- Compare neutral and sampled bounded joint poses against MuJoCo automatically.
- Check mass/inertia totals and representative joint limits against the compiled
  model, documenting any intentional approximation.
- Add automated regression tests rather than relying only on the executable
  smoke checks above.
- Keep exporter tests independent of Android; add Android tests only if a later
  public API change is made.

## Reviewed decisions

- Should the first exporter support only packaged `myoHand`, or all aliases whose
  compiled models satisfy the same rigid-body mapping?
  + It should support **all aliases** whose compiled models satisfy the same rigid-body mapping.
- Should unsupported collision geometry cause a hard failure in the MATLAB
  profile, or be omitted with a machine-readable warning?
  + It should cause a hard failure because we want this to at a minimum respect physics things like collisions.
- Should the first MATLAB runtime adapter be MEX, a generated C-library
  interface, or a localhost process bridge?
  + MEX
- Is `myoHand` expected only for kinematics/visualization in MATLAB, or is a
  rigid-body dynamics approximation also required?
  + A rigid-body dynamics approximation will be required.
