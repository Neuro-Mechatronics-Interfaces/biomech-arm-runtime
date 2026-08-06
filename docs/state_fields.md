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

## Index mappings

- **Activation channels ↔ actuators:** `manifest.activation_channels[i].index` is
  the MuJoCo actuator id; `ctrl`/`actuator_force` are in this order.
- **Sites:** `manifest.sites[k]` gives the name and MuJoCo site id for the k-th
  entry of `site_pose`/`site_vel`/`contact_force`. Palm, wrist, and fingertip
  sites are a subset; select them by name from the manifest.
- **Joints:** `qpos`/`qvel` follow MuJoCo's `jnt_qposadr`/`jnt_dofadr` ordering.
  A future manifest revision will publish an explicit joint→index table.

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
