# recordings/

Activation recordings and their replay outputs for deterministic-replay tests.

## `.bactr` — canonical activation recording (this milestone)

The versioned, self-describing format written by `biomech_replay --record` and
read by `biomech_replay --replay` / `biomech_viewer --replay`. It embeds the
schema version, model id/hash, package hash, MuJoCo version, activation interval,
channel count, exact channel ordering with control limits, per-frame sequence and
source timestamp, the excitation vector, an optional validity mask, reset markers,
annotations, optional state checkpoints, and a CRC-64 integrity footer. It
distinguishes *submitted* vs *applied* excitation per frame. Full specification and
determinism guarantees: [`../docs/viewer_replay.md`](../docs/viewer_replay.md).

It is deterministic (identical inputs → byte-identical files), streamable, and
parseable from C++/Python/Rust without MyoSuite (binary body under a JSON header —
no dependence on C struct padding).

## Flat `.f32` — legacy driver format

The original flat layout consumed by `biomech_server --replay`:
`[frame0 ch0..chN-1][frame1 ...]`, row-major float32, little-endian, with an
optional sidecar `<name>.json` (`{channel_count, rate_hz, model_id, model_hash}`).
Retained for the Phase 1 smoke driver; new recordings should use `.bactr`.
