# MATLAB integration

This directory contains a Windows MEX gateway for the repository's stable C ABI and smoke tests for the generated URDF. It does not reuse the Android JNI library. The MEX gateway is a pipe client; MuJoCo and `biomech.dll` run in `biomech_matlab_worker.exe` outside MATLAB.

## Build the MEX gateway

Build the desktop runtime first, then from MATLAB:

```matlab
build_biomech_mex
```

The helper defaults to:

```text
build/windows-prebuilt-release-msvc/bin
```

That directory must contain the matching `biomech.dll`, `mujoco.dll`, and `biomech_matlab_worker.exe`. Add it to the MATLAB process `PATH` before calling the MEX file, for example on Windows:

```matlab
repoRoot = 'C:/path/to/biomech-arm-runtime';
setenv('PATH', [fullfile(repoRoot, 'build', 'windows-prebuilt-release-msvc', 'bin') pathsep getenv('PATH')]);
```

For a source-built Windows configuration, pass the repository root and the directory containing the matching host-native runtime binaries:

```matlab
build_biomech_mex(repoRoot, buildBinDir)
```

The initial pipe gateway is Windows-only; a non-Windows MATLAB worker can be added later using the same serialized protocol.

## Lockstep bundle packaging

`build_biomech_mex` builds the MEX and then calls `stage_biomech_bundle` to copy the four artifacts that must never drift apart as one verified unit: the MEX (`biomech_mex.<mexext>`), the host-native worker (`biomech_matlab_worker.exe`), and the two runtime DLLs (`biomech.dll`, `mujoco.dll`). Staging aborts before touching the destination when any input is absent, assembles the bundle in a temporary staging directory, verifies the staged hashes, and only then swaps the set into place. A destination directory can be staged directly:

```matlab
stage_biomech_bundle(repoRoot, buildBinDir, destDir);
```

Alongside the artifacts it writes `biomech_bundle_provenance.json` recording the worker protocol version (`kProtocolVersion`), the negotiated native ABI (`major.minor`), the model capability dimensions (`nq`, `nv`, `nu`, `nsite`, `nbody`, and the capability flags), the runtime source revision (git `HEAD`, suffixed `-dirty` when the tree is modified), and a SHA-256 hash and byte count for every artifact. The provenance lets a consumer detect a mismatched MEX/worker/DLL set before loading it.

## Gateway commands

The initial gateway keeps ownership and data transfer explicit:

```matlab
workerExe = fullfile(repoRoot, 'build', 'windows-prebuilt-release-msvc', 'bin', 'biomech_matlab_worker.exe');
modelXml = fullfile(repoRoot, 'models', 'packaged', 'myoHand', 'model', 'model.xml');
h = biomech_mex('load', modelXml, false, workerExe); % false = paused/lockstep
manifest = jsondecode(biomech_mex('manifest', h));
u = zeros(1, numel(manifest.activation_channels), 'single');
biomech_mex('submit', h, uint64(1), int64(1), u);
biomech_mex('step', h, uint64(1));
s = biomech_mex('state', h);
biomech_mex('destroy', h);
```

`state` copies the native borrowed buffers into MATLAB-owned arrays. The gateway also serializes the low-rate control plane through the worker process:

```matlab
caps = biomech_mex('capabilities', h);  % ABI, manifest gates, and dimensions
biomech_mex('set_gravity', h, [0 0 -9.81]);
[a, status] = biomech_mex('inverse_activation', h, qpos, [], []);
[a, status] = biomech_mex('inverse_activation_for_joints', h, jointIndex, value, true);
[a, status] = biomech_mex('solve_activation_for_generalized_force', h, qpos, qfrc);
fit = biomech_mex('fit_observations', h, observations, fitOptions);
pose = biomech_mex('evaluate_pose', h, qpos);
[cmc, status] = biomech_mex('solve_cmc_trajectory', h, qposFrames, timestampsNs, cmcOptions);
```

`inverse_activation` and the generalized-force and CMC solvers return their best-effort output with `status == -12` when the native solve is infeasible. All other nonzero native errors are raised as `biomech_mex:worker_status`. Older ABIs and model packages fail with the stable `biomech_mex:unsupported_abi` or `biomech_mex:unsupported_capability` identifiers. `capabilities` exposes the same gates before an application advertises a control-plane feature.

`fit_observations` takes a scalar struct with `space` (`'world_3d'` or `'image_2d'`), `capture_time_ns`, `target_type`, `target_id`, `point` (N-by-3), and `confidence`; `image_2d` additionally requires a `camera` struct. Its result owns copied `qpos` and diagnostics. `solve_cmc_trajectory` takes an N-by-nq qpos matrix (one frame per row) and returns a nu-by-N activation matrix with input-aligned int64 timestamps and copied diagnostics. Optional CMC derivative matrices use the same row convention.

The worker protocol is versioned and bounds every request and response to 64 MiB. It remains serialized and separate from the submit/state path; no MATLAB call links MuJoCo into the MEX process. Destroying the last MATLAB handle sends an orderly worker shutdown after native handle teardown. `workerExe` may be omitted when `BIOMECH_MATLAB_WORKER` is set. Destroying the last MATLAB handle releases all native MuJoCo objects outside MATLAB.

## URDF smoke test

```matlab
robot = test_urdf_import('build/urdf_export_myoHand/myoHand.urdf');
```

`importrobot` and `rigidBodyTree` require Robotics System Toolbox. The URDF is the rigid-body approximation; the MEX gateway is the path to the native MuJoCo muscle runtime. They can be used together, but the URDF does not replace the MuJoCo model.

## myoHand native-parity regression

`test_urdf_native_parity.m` imports the checked-in myoHand URDF with its local
mesh path, validates the report name maps and rigid-body metadata, and compares
neutral plus 25% and 75% bounded joint postures with `bio_evaluate_pose` through
the MEX worker. It validates only rigid-body transforms, masses, principal
inertias, position limits, and compiled mesh vertex/face counts. The report's
listed muscles, tendons, wrapping, contacts, actuator limits, and solver
settings remain intentional MuJoCo-only approximations.

```matlab
results = runtests('tools/urdf_exporter/matlab/test_urdf_native_parity.m');
assertSuccess(results)
```

Set `BIOMECH_URDF_PARITY_REPORT` to preserve the compact JSON result at a CI
artifact path; otherwise the test writes it under MATLAB's temporary directory.

For packaged inputs, the gateway resolves the complete package manifest next to the model; this avoids coupling MATLAB to older desktop runtime builds whose ABI manifest response may be truncated. Simulation state still comes from the native worker through the C ABI.

## Control-plane validation

After building the worker and MEX, run:

```matlab
results = runtests('tools/urdf_exporter/matlab/test_biomech_control_plane.m');
assertSuccess(results)
```

The test checks worker capability dimensions, gravity, inverse/force output shape and status, pose dimensions, CMC timestamp ownership, and orderly teardown. It also runs a positive kinematic-fit regression and bundle checks:

- `testPositiveSiteFitRegression` fits the model's own site-0 world position and asserts `qpos` length equals `nq`, `matched_count == 1`, `rejected_count == 0`, `converged`, near-zero before/after residuals that do not worsen, the echoed capture timestamp, a positive `model_generation`, and that the live `qpos` is unchanged (fits are candidate-only).
- `testMultiPointSiteAndBodyBatches` fits multi-point SITE and BODY identity batches and asserts every observation matches with the live state untouched.
- `testInvalidFitInputs` asserts the native fitter rejects an out-of-range target id, an invalid `target_type`, and an `image_2d` batch without camera metadata (all `biomech_mex:worker_status`), and that a zero-confidence observation is counted as `rejected` while the batch still solves.
- `testImageCameraFit` projects the true site with pinhole camera metadata and asserts the image-space fit matches with a small residual.
- `testStagedBundleProvenance` locates the staged/checked-in bundle (via `BIOMECH_MATLAB_BUNDLE_DIR` or the Mudra `matlab` directory), verifies every recorded artifact hash against the on-disk file, and loads the checked-in worker/MEX to produce a valid identity fit whose candidate leaves the live state unchanged.

Set `BIOMECH_MATLAB_BUNDLE_DIR` to point the bundle-provenance test at a specific staged bundle (CI stages into a scratch directory and sets this variable). The malformed-fit rejection remains part of `testControlPlane`.
