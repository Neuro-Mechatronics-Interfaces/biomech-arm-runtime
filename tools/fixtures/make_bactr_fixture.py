#!/usr/bin/env python3
"""Generate a deterministic .bactr activation recording as a cross-platform replay
fixture, WITHOUT MuJoCo or the native runtime.

The byte layout matches src/replay/activation_recording.{hpp,cpp} exactly:

    [8]  magic  = "BIOMACR\\x01"
    [4]  uint32 header_len (LE)
    [N]  header JSON (UTF-8)
    ...  'F' frame records
    'E'  footer: uint64 frame_count, uint64 crc64  (CRC-64/XZ over all prior bytes)

CRC is CRC-64/XZ (reflected ECMA-182, poly 0xC96C5795D7870F42, init/xorout ~0),
identical to crc64_update() in activation_recording.cpp, so the C++ RecordingReader
reads the file as ReadStatus::Ok with a matching CRC.

The activation pattern is fixed and self-contained (a per-channel staggered pulse
train), so the same fixture drives identical lockstep replay on Windows and Android,
which is the whole point of the cross-platform tolerance comparison (Phase L).

Usage:
    python tools/fixtures/make_bactr_fixture.py \
        --model myoElbow --channels 6 --frames 200 \
        --out recordings/fixtures/myoElbow_pulse.bactr
"""
from __future__ import annotations

import argparse
import json
import struct

MAGIC = b"BIOMACR\x01"
SCHEMA_VERSION = 1
POLY = 0xC96C5795D7870F42  # reflected


def _crc64_table() -> list[int]:
    table = []
    for n in range(256):
        c = n
        for _ in range(8):
            c = (c >> 1) ^ POLY if (c & 1) else (c >> 1)
        table.append(c & 0xFFFFFFFFFFFFFFFF)
    return table


_TABLE = _crc64_table()


def crc64_xz(data: bytes) -> int:
    crc = 0xFFFFFFFFFFFFFFFF
    for b in data:
        crc = _TABLE[(crc ^ b) & 0xFF] ^ (crc >> 8)
    return crc ^ 0xFFFFFFFFFFFFFFFF


def excitation(seq: int, channels: int) -> list[float]:
    """Deterministic staggered pulse train, values in [0, 1]. Channel k pulses for
    20 frames starting at frame 10*k, so lockstep replay exercises each muscle."""
    out = []
    for k in range(channels):
        start = 10 * k
        phase = seq - start
        if 0 <= phase < 20:
            # Smooth half-sine pulse peaking at 0.8.
            import math

            val = 0.8 * math.sin(math.pi * phase / 20.0)
        else:
            val = 0.001  # model minimum excitation
        out.append(round(val, 6))
    return out


def build(model: str, channels: int, frames: int, interval: float) -> bytes:
    header = {
        "schema_version": SCHEMA_VERSION,
        "model_id": model,
        "model_hash": "",
        "package_hash": "",
        "mujoco_version": "3.2.6",
        "activation_interval_s": interval,
        "channel_count": channels,
        "channels": [{"name": f"m{k}", "minimum": 0.001, "maximum": 1.0} for k in range(channels)],
        "default_semantics": "submitted",
        "has_validity": False,
        "start_timestamp_policy": "source_time_ns as recorded",
        "created_wall_ns": None,  # reproducible: no wall time
        "writer": "make_bactr_fixture.py 1.0",
    }
    hj = json.dumps(header, separators=(",", ":")).encode("utf-8")

    body = bytearray()
    body += MAGIC
    body += struct.pack("<I", len(hj))
    body += hj

    for seq in range(frames):
        exc = excitation(seq, channels)
        body += b"F"
        body += struct.pack("<B", 0)  # kind = submitted
        body += struct.pack("<H", 0)  # flags
        body += struct.pack("<Q", seq)  # sequence
        body += struct.pack("<q", seq * int(interval * 1e9))  # source_time_ns
        body += struct.pack("<I", channels)
        for v in exc:
            body += struct.pack("<f", v)

    # Footer 'E': frame_count then crc64 over everything written so far.
    body += b"E"
    body += struct.pack("<Q", frames)
    crc = crc64_xz(bytes(body))  # CRC excludes the crc field itself (not yet appended)
    body += struct.pack("<Q", crc)
    return bytes(body)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default="myoElbow")
    ap.add_argument("--channels", type=int, default=6)
    ap.add_argument("--frames", type=int, default=200)
    ap.add_argument("--interval", type=float, default=0.010)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    data = build(args.model, args.channels, args.frames, args.interval)
    import os

    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    with open(args.out, "wb") as f:
        f.write(data)
    print(f"wrote {args.out} ({len(data)} bytes, {args.frames} frames, {args.channels} channels)")


if __name__ == "__main__":
    main()
