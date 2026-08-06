# models/

- `source/` — pinned source MJCF from MyoSuite (or a submodule). Not committed
  wholesale; pin the commit in [`versions.lock`](../versions.lock).
- `packaged/` — self-contained model directories produced by
  `tools/model_packager` (meshes, textures, rewritten MJCF). Git-ignored;
  regenerate from source.
- `manifests/` — generated machine-readable manifests, one per packaged model.

Progression: `myoElbow → myoHand → myoArmNoHandMuscles → myoArm` (production
target). Smaller models make activation semantics, tendon routing, contacts, and
numerical stability far easier to debug.

Preserve Apache-2.0 attribution/licensing headers from MuJoCo and MyoSuite
assets when packaging (see [`../NOTICE`](../NOTICE)).
