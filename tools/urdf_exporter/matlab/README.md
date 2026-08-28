# MATLAB integration

This directory contains a Windows MEX gateway for the repository's stable C ABI
and smoke tests for the generated URDF. It does not reuse the Android JNI
library. The MEX gateway is a pipe client; MuJoCo and `biomech.dll` run in
`biomech_matlab_worker.exe` outside MATLAB.

## Build the MEX gateway

Build the desktop runtime first, then from MATLAB:

```matlab
build_biomech_mex
```

The helper defaults to:

```text
build/windows-prebuilt-release-msvc/bin
```

That directory must contain the matching `biomech.dll`, `mujoco.dll`, and
`biomech_matlab_worker.exe`. Add it to the MATLAB process `PATH` before calling the MEX file,
for example on Windows:

```matlab
repoRoot = 'C:/path/to/biomech-arm-runtime';
setenv('PATH', [fullfile(repoRoot, 'build', 'windows-prebuilt-release-msvc', 'bin') pathsep getenv('PATH')]);
```

For a source-built Windows configuration, pass the repository root and the
directory containing the matching host-native runtime binaries:

```matlab
build_biomech_mex(repoRoot, buildBinDir)
```

The initial pipe gateway is Windows-only; a non-Windows MATLAB worker can be
added later using the same serialized protocol.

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

`state` copies the native borrowed buffers into MATLAB-owned arrays. The
gateway exposes the core load/manifest/submit/step/state/destroy path only;
inverse and fitting APIs can be added after the basic adapter is validated.
`workerExe` may be omitted when `BIOMECH_MATLAB_WORKER` is set. Destroying the
last MATLAB handle terminates the worker process, releasing all native MuJoCo
objects without entering a blocking native destructor in MATLAB.

## URDF smoke test

```matlab
robot = test_urdf_import('build/urdf_export_myoHand/myoHand.urdf');
```

`importrobot` and `rigidBodyTree` require Robotics System Toolbox. The URDF is
the rigid-body approximation; the MEX gateway is the path to the native MuJoCo
muscle runtime. They can be used together, but the URDF does not replace the
MuJoCo model.

For packaged inputs, the gateway resolves the complete package manifest next to
the model; this avoids coupling MATLAB to older desktop runtime builds whose
ABI manifest response may be truncated. Simulation state still comes from the
native worker through the C ABI.
