# URDF exporter

`biomech_urdf_exporter` converts a compiled MuJoCo model package into a deterministic, MATLAB-friendly URDF package. It supports any packaged alias whose model uses supported rigid-body joints and collision geometries; the input is not hard-coded to `myoHand`.

## Build

The exporter is included in the normal CMake build:

```powershell
cmake --build --preset windows-prebuilt-release-msvc --target biomech_urdf_exporter
# The same build also produces biomech_matlab_worker.exe for MATLAB.
cmake --build --preset windows-prebuilt-release-msvc --target biomech_matlab_worker
```

## Export

```powershell
build\windows-prebuilt-release-msvc\bin\biomech_urdf_exporter.exe `
    --model-package models\packaged\myoHand `
    --output build\urdf_export_myoHand
```

The package contains:

```text
<output>/
  myoHand.urdf
  report.json
  meshes/*.obj
  metadata/licenses/       # when present in the input package
```

`--profile matlab-rigid` is the default. `--profile structural` is accepted as an explicit profile for future structural differences; both currently use the same loss-aware rigid-body mapping. Use `--force` to replace an existing output.

Other models can be exported the same way. For `myoElbow`: 
```powershell
build\windows-prebuilt-release-msvc\bin\biomech_urdf_exporter.exe `
    --model-package models\packaged\myoElbow `
    --output build\urdf_export_myoElbow
``` 
and for `arm26`: 
```powershell
build\windows-prebuilt-release-msvc\bin\biomech_urdf_exporter.exe `
    --model-package models\packaged\arm26 `
    --output build\urdf_export_arm26
```


## Mapping and limitations

- Bodies become links. Hinge and slide joints become revolute and prismatic joints. Multi-joint bodies receive deterministic massless intermediary frame links so no source degree of freedom is silently dropped.
- Compiled MuJoCo meshes are written as local OBJ assets, avoiding dependence on the original MJCF asset paths. Capsules become a cylinder plus two endpoint spheres. Ellipsoid collision geoms become deterministic triangulated mesh approximations because URDF has no ellipsoid primitive.
- Unsupported collision geometry and free/ball joints are hard errors. For example, the configured dynamic `prop_ball` in the current `myoArm` package uses a free joint and is rejected rather than exported incompletely.
- World-body scene geometry is intentionally omitted from the robot tree. Muscle actuators, activation dynamics, tendons, wrapping, sites, sensors, equality constraints, solver settings, and MuJoCo actuator force semantics are listed in `report.json` rather than encoded as URDF.
- `report.json` records compiled-model rigid-body mass/principal-inertia values, exported joint ranges, and source mesh vertex/face counts. The MATLAB native-parity regression consumes these fields as the generated package's machine-readable rigid-body baseline.

For MATLAB import and the host-native C-ABI adapter, see [`matlab/README.md`](matlab/README.md). 
