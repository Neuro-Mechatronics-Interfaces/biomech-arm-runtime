# bindings/rust/ (placeholder)

A Rust wrapper over the C ABI (`include/biomech/biomech_api.h`). Bindings are a
replaceable layer; the C ABI is the stable product, so a Rust-first rewrite is
explicitly out of scope — it would add binding/versioning work without improving
simulation speed.

Plan:
- `-sys` crate: `bindgen` over `biomech_api.h`, linking `biomech.dll`.
- Safe crate: RAII `Runtime` wrapping `bio_create`/`bio_destroy`, with
  `submit_activation` / `poll_state` and typed views over the manifest.
