# Model packaging (Phase 2)

`tools/model_packager` turns a MyoSuite/MuJoCo MJCF entry model into a self-contained, validated package that the native runtime loads without MyoSuite or any Python at runtime. Validation uses the native `model_probe` executable, which links the exact pinned MuJoCo (3.2.6) the runtime uses — so the MuJoCo Python bindings are never required.

## Pipeline

```
entry MJCF
  -> recursive include/asset dependency graph   (resolver.py)
  -> stable-name audit                            (names.py)
  -> staging tree: copy assets, rewrite paths, strip compiler dirs (packager.py)
  -> native MuJoCo validation                     (model_probe -> validate.py)
  -> runtime + dependency + provenance manifests  (manifests.py)
  -> atomic replace of the output directory
```

## Prerequisites

- Build the native validator once (it ships with the runtime build):
  `cmake --build --preset windows-prebuilt-release-msvc` produces
  `build/windows-prebuilt-release-msvc/bin/model_probe.exe`. The packager finds it
  automatically (newest `build/*/bin`), or pass `--probe` / set
  `BIOMECH_MODEL_PROBE`.
- Python deps (build-time only): `pip install -r tools/model_packager/requirements.txt`
  (lxml + pytest). Ensure the built `bin/` directory is on `PATH` when the
  packager runs so `model_probe.exe` can load `mujoco.dll`.

## Obtaining MyoSuite model assets

MyoSuite is a **source of models only** — not a runtime dependency. It is pinned and vendored by a bootstrap script (records exact commits in `versions.lock`):

```powershell
pwsh tools/bootstrap/fetch_myosuite.ps1
$env:MYOSUITE_ROOT = "$PWD\vendor\myosuite"   # or pass --source-root
```

This blob-filters the clone, checks out the pinned MyoSuite commit, initializes **only** the `myo_sim` (SimHive) submodule at its pinned commit — the manipulation- object submodules are not needed — and verifies both HEADs.

The alias table in `tools/model_packager/config/models.json` maps `myoElbow / myoHand / myoArmNoHandMuscles / myoArm` to their simhive entry paths relative to the source root (verified against the pinned tree). Explicit `--entry` always overrides an alias. See [`myosuite_models.md`](myosuite_models.md) for the pinned commits, verified dimensions, timing policy, activation semantics, state schema, benchmarks, and the note that `myoArmNoHandMuscles` has no standalone XML (it is an mjSpec runtime edit of `myoarm.xml`).

## Packaging a model

By alias (needs `--source-root` or `$MYOSUITE_ROOT`):

```powershell
python tools\model_packager\package_model.py --model myoElbow `
    --source-root %MYOSUITE_ROOT% `
    --output models\packaged\myoElbow --model-id myoElbow --emit-mjb
```

By explicit entry (path relative to CWD or absolute):

```powershell
python tools\model_packager\package_model.py `
    --entry vendor\mujoco\model\tendon_arm\arm26.xml `
    --source-root vendor\mujoco\model\tendon_arm `
    --output models\packaged\arm26 --model-id arm26 --emit-mjb --force
```

Preview without writing anything:

```powershell
python tools\model_packager\package_model.py --entry <xml> --output <dir> --dry-run
```

### CLI flags

| Flag | Meaning |
| --- | --- |
| `--model <alias>` / `--entry <xml>` | model source (explicit entry wins) |
| `--source-root <dir>` | containment boundary for resolution (else `$MYOSUITE_ROOT`/`$MYOSUITE_MODEL_ROOT`, else entry dir) |
| `--output <dir>` | package directory (required) |
| `--model-id <id>` | stable id in the manifest (default: alias or entry stem) |
| `--emit-mjb` | also compile + validate a version-pinned `.mjb` |
| `--force` | overwrite an existing package |
| `--strict-names` | treat unnamed runtime-facing actuators as errors |
| `--timestamp` | record a wall-clock time (default: reproducible, omitted) |
| `--steps N` | zero-control validation steps (default 20) |
| `--probe <path>` | explicit `model_probe` path |
| `--dry-run` / `--verbose` / `--version` / `--help` | as named |

Nonzero exit on any failure (dependency, validation, or packaging error).

## Package structure

```
<output>/
  model/
    model.xml            # rewritten, self-contained entry
    model.mjb            # optional (--emit-mjb), tied to MuJoCo 3.2.6
    includes/<src-rel>/  # included MJCF, structure preserved from source root
    meshes/<src-rel>/    # copied meshes
    textures/<src-rel>/  # copied textures
    other-assets/<src-rel>/  # hfields, etc.
  manifest/
    model_manifest.json      # runtime-consumable; schema shared with bio_get_manifest
    dependency_manifest.json # every final packaged file + sha256 + which XML references it
  metadata/
    source_provenance.json   # source entry/root/revision, hashes, MuJoCo version
    licenses/                # copied LICENSE/NOTICE files found near the source
```

### Path rewriting

- `<include file>` is rewritten to a path relative to the including file's
  packaged location (MuJoCo resolves includes relative to the including file).
- Asset `file=` attributes are rewritten to their packaged path relative to
  `model/`, and `meshdir`/`texturedir`/`assetdir` are stripped from all
  `<compiler>` elements — so every asset resolves against the main model
  directory uniformly, regardless of which (possibly included) file declared it.
- Comments, including upstream Apache license headers, and attribute order are
  preserved (lxml; no regex text munging).
- Files with the same basename from different source directories never collide:
  packaged paths mirror the source-relative structure under a role directory.

## Manifest fields

`model_manifest.json` is the shared runtime manifest (`schema_version: 4`, the same shape `bio_get_manifest` returns) plus a `package` envelope:

- top level: `model_id`, `model_display_name`, `model_hash`, `mujoco_version`,
  `physics_timestep_s`, `substeps_per_frame`, `frame_period_s`, `counts`
  (`nq,nv,nu,na,nbody,njnt,ntendon,nsensor,nsensordata,ngeom,nsite,nmesh`).
  `model_hash` is the compiled model's canonical identity: the SHA-256 of the
  emitted `model/model.mjb` when `--emit-mjb` is set, else of the staged entry
  XML. It is always nonempty (consumers such as the MATLAB `biomech.MexSession`
  reject an empty `model_hash`) and is distinct from the whole-package
  `package_hash` in the `package{}` envelope.
- `activation_channels[]`: `index`, `name`, `units`, `minimum`/`maximum`,
  `is_muscle` (from MuJoCo gain/bias type, never name heuristics),
  `has_activation`, `act_index`/`act_num` (activation-state address; `nu != na`
  in general), and raw `gaintype`/`biastype`/`dyntype`.
- `joints[]`, `tendons[]`, `sensors[]`, `sites[]`: index→name mappings with
  types/addresses/ranges. `state_fields[]`: the dense state-array dictionary.
- `muscle_viz_geometry`: additive schema 1 contract with a dense actuator channel
  fingerprint, body-local path points sourced from spatial-tendon sites and
  wrapping geoms, provenance flags, and `omitted_channel_indices`. It is resolved
  from the compiled MuJoCo model; no screen-space or name-based anatomy is
  generated by the packager.
- `package{}`: `package_hash`, `source_entry`/`source_root`/`source_revision`,
  `validation` summary, optional `mjb` round-trip result, `dependency_count`,
  reproducibility policy. `source_files[]`: every packaged file with the SHA-256
  of its final staged bytes; XML files may differ from their source bytes because
  packaging rewrites relative paths before serialization.

## Loading a packaged model in the runtime

```powershell
bin\biomech_server.exe --model-package models\packaged\arm26 --frames 200
bin\biomech_benchmark.exe --model-package models\packaged\arm26 --seconds 10
```

A directory argument is auto-detected as a package (resolved to `model/model.xml`, else `model.mjb`); a file argument is loaded directly. The apps discover channel count and dimensions from the model — nothing is hard-coded.

## `.mjb` limitations

`.mjb` is a compiled binary tied to the exact MuJoCo version (3.2.6 here) and platform. It is a deployment convenience, not the portable artifact — the XML package is authoritative. `--emit-mjb` compiles it only after XML validation passes, reloads it, and checks that `nq/nv/nu/na` match the XML-loaded model (recorded under `package.mjb`). Do not ship a `.mjb` across MuJoCo versions.

## Reproducibility

By default timestamps are omitted, so identical inputs yield a byte-identical package and a stable `package_hash` (verified by `test_deterministic_output_hash` and by repackaging arm26). Pass `--timestamp` to record wall-clock time when provenance requires it.

## Tests

```powershell
pip install -r tools\model_packager\requirements.txt
# Ensure model_probe.exe + mujoco.dll are on PATH for the integration tests:
$env:PATH = "$PWD\build\windows-prebuilt-release-msvc\bin;$env:PATH"
python -m pytest tests\model_packager -q
```

Resolver and name tests need no MuJoCo. Packaging tests need `model_probe` (skipped otherwise). The MyoSuite test is skipped with a reason unless `MYOSUITE_ROOT` is set.

## Known limitations / next steps

- `myoElbow`, `myoHand`, and `myoArm` are packaged and fully validated against the
  pinned MyoSuite tree (0 MuJoCo warnings, `.mjb` round-trip, reproducible hashes,
  active physics tests, benchmarks). `arm26` remains as a MyoSuite-free smoke
  model. See [`myosuite_models.md`](myosuite_models.md).
- `myoArmNoHandMuscles` has no standalone entry XML; it is an mjSpec runtime edit
  of `myoarm.xml` and is not statically generated by this pipeline.
- The contact-force manifest field remains a first-pass per-site summary
  (see [state_fields.md](state_fields.md)).
- Personalization (Phase 7) will hook into this pipeline (apply subject
  parameters while staging), not the runtime loop.

**Next model in the progression:** `myoElbow` → `myoHand` → `myoArmNoHandMuscles` → `myoArm`. With `MYOSUITE_ROOT` set, run the alias command above; the same pipeline applies with no model-specific code.
