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

The test checks worker capability dimensions, gravity, inverse/force output shape and status, pose dimensions, CMC timestamp ownership, malformed fit rejection, and orderly teardown. 
