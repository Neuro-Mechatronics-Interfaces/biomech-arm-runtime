# State-field dictionary

Every array in `BioStateFrame` is dense and index-aligned to the model. The
manifest (`bio_get_manifest`) is the authoritative source for counts, channel
names, and site names; this document fixes units, reference frames, coordinate
conventions, and validity conditions for each field.

Array pointers returned by `bio_poll_state` **borrow** runtime-internal storage
that is valid only until the next `bio_poll_state` call on the same handle. Copy
anything you need to retain.

| Field | Count | Units | Frame | Convention / notes |
| --- | --- | --- | --- | --- |
| `qpos` | `nq` | model-dependent | generalized | MuJoCo joint order. Free joints pack `(x,y,z, qw,qx,qy,qz)`; hinge/slide are scalar. |
| `qvel` | `nv` | model-dependent | generalized | MuJoCo DOF order; differs from `qpos` for quaternion joints. |
| `qacc` | `nv` or `0` | model-dependent | generalized | Present only when `emit_qacc` is set in `BioConfig`. |
| `ctrl` | `nu` | normalized excitation | actuator | Last excitation applied to `mjData.ctrl`, in channel order (= actuator order). |
| `act` | `na` | model-dependent | actuator | Internal muscle activation state (`mjData.act`); empty if no stateful actuators. |
| `actuator_force` | `nu` | N or N·m | actuator | Scalar actuator force (`mjData.actuator_force`). |
| `qfrc_actuator` | `nv` | N or N·m | generalized | Generalized actuator forces / joint torques (`mjData.qfrc_actuator`). |
| `ten_length` | `ntendon` | m | tendon | Tendon lengths. |
| `ten_velocity` | `ntendon` | m/s | tendon | Tendon velocities. |
| `site_pose` | `7 · nsite` | m and unit quaternion | world | Per site: `px,py,pz, qw,qx,qy,qz`. Quaternion is `(w,x,y,z)`, from `site_xmat`. |
| `site_vel` | `6 · nsite` | m/s and rad/s | world | Per site: `vx,vy,vz, wx,wy,wz` (linear first, then angular). |
| `contact_force` | `3 · nsite` | N | world | Per site: net contact force `fx,fy,fz` on the site's body. First-pass summary (see below). |
| `sensordata` | `nsensordata` | sensor-dependent | sensor | Raw `mjData.sensordata` passthrough; interpret via the model's sensor definitions. |
| `afferent_ia` | `nspindle` | imp/s | muscle | Group-Ia (muscle-spindle) firing rate, one per spindle muscle. `NaN` where the fusimotor mode is off. Appended in ABI minor 3 (size-gated on `struct_size`). See below. |
| `body_pose` | `7 · nbody` | m and unit quaternion | world | Per body: `px,py,pz, qw,qx,qy,qz`. Same `(w,x,y,z)` quaternion and world frame as `site_pose`. Index-aligned to the manifest `bodies` list (body 0 = world). From `mjData.xpos`/`xquat`. Appended in ABI minor 6 (size-gated on `struct_size`). See below. |

## Muscle-spindle afferents (ABI minor 3)

`afferent_ia` is the estimated group-Ia firing rate per **muscle** actuator,
computed post-step from `mjData.actuator_length`/`actuator_velocity` (the
fibre-ish drive, not tendon length) via the Prochazka & Gorassini (1998) model
(`src/afferent/spindle.*`). The spindle-muscle set, per-muscle parameters, and the
active fusimotor mode are published once in the manifest `afferent` section. The
block is **gated** on `BioConfig.fusimotor_mode` (`BioFusimotorMode`):

- `BIO_FUSIMOTOR_OFF` (default) — every `afferent_ia` entry is `NaN`.
- `BIO_FUSIMOTOR_STATIC_BIAS` — fixed static fusimotor bias only.
- `BIO_FUSIMOTOR_FROM_ALPHA` — adds an EMG-linked dynamic term from each muscle's
  applied excitation (no new input stream).
- `BIO_FUSIMOTOR_EXPLICIT` — per-spindle gamma supplied via `bio_submit_fusimotor`
  (a second lock-free ring; `count` == manifest spindle count, freshest-wins).

**Calibration:** the default coefficients are the paper's *hamstring* fit (length
in mm, velocity in mm/s; `l_ref` = resting fascicle length so the length term is
zero at rest). They do **not** transfer unchanged to arm muscles — recalibrate per
muscle or renormalize to `L/L0`.

## Per-body world poses & mesh geometry (ABI minor 6)

`body_pose` is the world pose of every MuJoCo body, 7 doubles each
(`px,py,pz, qw,qx,qy,qz`) copied straight from `mjData.xpos`/`mjData.xquat`
(`xquat` is already `w,x,y,z`). It uses the **same** world frame and quaternion
convention as `site_pose`, so a consumer's existing world→screen projection
applies unchanged. The array is index-aligned to the manifest `bodies` list;
body 0 is the world body (identity at the origin). The field is appended and
**size-gated** on `struct_size`: a caller compiled against ABI minor ≤ 5 passes
the smaller `sizeof(BioStateFrame)` and never sees it.

To draw packaged per-bone meshes skinned to the live pose, combine `body_pose`
with the one-shot **`bio_get_mesh_geometry`** export. The mesh↔body binding and
each mesh's local (mesh→body) frame live in the compiled `mjModel`, not reliably
in `model.xml`, so they are exported from the runtime rather than re-parsed
downstream. `bio_get_mesh_geometry` returns one `BioMeshGeom` per render geom of
type mesh (`geom_type[i] == mjGEOM_MESH`):

- `body_index` — owning MuJoCo body id (`geom_bodyid`); index into `body_pose`.
- `local_pos` / `local_quat` — the geom frame relative to its body
  (`geom_pos`/`geom_quat`; quaternion `w,x,y,z`).
- `vertices` — mesh-local `xyz` triples (`mesh_vert` sliced by `mesh_vertadr`/`mesh_vertnum`).
- `indices` — triangle vertex indices, **0-based within this geom's own
  `vertices`** (exactly as MuJoCo stores `mesh_face`; no global offset).

It is a **load-time one-shot** (resolved once and cached in the handle); all
pointers borrow immutable `mjModel` storage and stay valid until `bio_destroy`.
Compose per frame:

```
world_vertex = body_pose[body_index] ∘ {local_pos, local_quat} ∘ vertex
```

## Extrinsic forces / resting surfaces (ABI minor 3)

`bio_set_mocap_pose`, `bio_set_body_wrench`, and `bio_set_gravity` are low-rate
control-plane calls (staged under the sim mutex, applied before the next
`mj_step`; not the activation ring). Scene primitives are a fixed pool declared at
package time (`mjModel` is immutable) and listed in the manifest `scene` section:
`scene.mocap` (kinematic anchors addressed by 0-based mocap index) and
`scene.dynamic_bodies` (free-joint props). `xfrc_applied` is never auto-cleared, so
a held load persists until changed (all-zero clears it). Save/restore blobs are
`format_version` 2 and now include `mocap_pos/quat` + `xfrc_applied`.

## Index mappings

- **Activation channels ↔ actuators:** `manifest.activation_channels[i].index` is
  the MuJoCo actuator id; `ctrl`/`actuator_force` are in this order.
- **Sites:** `manifest.sites[k]` gives the name and MuJoCo site id for the k-th
  entry of `site_pose`/`site_vel`/`contact_force`. Palm, wrist, and fingertip
  sites are a subset; select them by name from the manifest.
- **Joints:** `qpos`/`qvel` follow MuJoCo's `jnt_qposadr`/`jnt_dofadr` ordering.
  The manifest already publishes `joints` entries with `index`, `name`, `type`, `qposadr`, `dofadr`, `limited`, and `range`. Use addresses rather than treating joint IDs as array offsets; scene free joints make `nq` and `nv` differ.
- **Bodies:** the manifest now includes a `bodies` array (`index`, `name`,
  `parent`) so output-profile body references (e.g. the hand-root body) and the
  viewer's camera-tracking targets resolve names to ids once at init.

## Curated output profiles (subsets)

The full state frame always exposes every site. Package metadata may additionally
declare `output_profiles` naming a recommended **subset** of sites (plus a
hand-root body) for common online use — e.g. `online_emg_default` with fingertip
and arm-marker landmarks. This is metadata only: the state ABI is unchanged and
the full output remains available. A consumer resolves a profile's site names to
dense indices once (the k-th manifest site is `site_pose[7k..7k+6]`) and copies
only the subset per frame, with no per-frame string lookups. See
[`viewer_replay.md`](viewer_replay.md) (Curated output profiles).

## Deterministic stepping (ABI minor 2)

`bio_step_frame(h, frames)` advances the simulation synchronously on a
deterministic, wall-clock-independent clock (valid only while the runtime is
paused). It exists for lockstep replay and regression tests and uses the same
production stepping path (clamp / missing-input / substep policy) as the threaded
loop. See [`viewer_replay.md`](viewer_replay.md) (Replay).

## Validity conditions

- `BIO_STATE_VALID` is set on every well-formed snapshot.
- `BIO_STATE_MISSING_INPUT` / `BIO_STATE_DECAYING`: no fresh activation frame was
  applied this frame; the runtime is holding or decaying per the missing-input
  policy. `ctrl` reflects the held/decayed values actually applied.
- `BIO_STATE_NUMERICAL_WARN`: an `mjWARNING` fired during the frame; see
  `numerical_warning_count`.
- `BIO_STATE_DIVERGED`: a NaN/Inf was detected in `qpos`/`qvel`. The snapshot is
  still delivered so consumers can react, but state past this point is invalid
  until `bio_reset`.

## Contact-force summary caveat

`contact_force` is a **first-pass** per-site summary: for each contact, the 3D
force is resolved into world coordinates (`mj_contactForce` composed with the
contact frame) and added to any selected site whose body participates, with sign
giving the net force on that body. It does not disambiguate multiple contacts on
the same body, nor does it attribute force to a specific geom. For per-geom or
per-fingertip-pad detail, add dedicated MuJoCo `touch`/`force` sensors to the
model and read them from `sensordata`.
