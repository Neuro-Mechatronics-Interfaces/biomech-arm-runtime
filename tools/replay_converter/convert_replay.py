#!/usr/bin/env python3
"""replay_converter (Phase 1/4 support) -- STUB.

Convert between activation-recording formats and the flat float32 layout the
runtime driver consumes: [frame0 ch0..chN-1][frame1 ...], row-major, little-endian.

Planned inputs: CSV, NPY, and decoder logs. Planned outputs: the flat .f32 blob
loaded by `biomech_server --replay`, plus a sidecar JSON (channel_count, rate,
model_id) for validation against a runtime manifest.
"""
from __future__ import annotations

import argparse
import sys


def main() -> int:
    ap = argparse.ArgumentParser(description="Convert activation recordings (STUB).")
    ap.add_argument("input")
    ap.add_argument("output")
    ap.add_argument("--channels", type=int, help="channel count for validation")
    ap.parse_args()
    print("replay_converter is not implemented yet; see docstring.", file=sys.stderr)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
