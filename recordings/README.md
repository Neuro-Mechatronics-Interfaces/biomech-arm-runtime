# recordings/

Activation recordings and their replay outputs for deterministic-replay tests.

Flat format consumed by `biomech_server --replay` and the replay tests:
`[frame0 ch0..chN-1][frame1 ...]`, row-major float32, little-endian. A sidecar
`<name>.json` should record `{channel_count, rate_hz, model_id, model_hash}` so a
recording can be validated against a runtime manifest before replay.
