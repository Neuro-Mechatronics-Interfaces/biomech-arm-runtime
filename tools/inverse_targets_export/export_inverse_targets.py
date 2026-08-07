"""Export biomech_inverse_targets.json (schema v2, rate-aware) for a packaged
model by running the ABI-0.4.0 inverse solver offline.

The output is a subject-independent table of physically-derived muscle-activation
targets. For each of 14 named digit/wrist movements it gives, over a grid of
posture LEVEL x signed movement RATE, the per-actuator activation that produces
that (posture, velocity) state under the model's gravity + passive + damping +
force-velocity dynamics. The MyoHID app aligns these to EMG channels by actuator
name and regresses EMG -> activation against them.

WHY v2 (rate axis): a pure quasi-static hold of myoHand barely loads the digits
(gravity torque ~0.17 N.m total) and sits near passive equilibrium, so holding a
posture needs ~0 active agonist force -- the agonists never light up and 13/14
movements are non-discriminative (see README "v1 finding"). Adding a signed rate
= d(level)/dt drives qvel, so the agonists must fire against joint damping and the
muscle force-velocity curve, with the correct sign (positive rate -> flexors,
negative -> extensors). rate 0 recovers the quasi-static hold.

    python export_inverse_targets.py \
        --model models/packaged/myoHand/model/model.xml \
        --dll   build/windows-prebuilt-release-msvc/bin/biomech.dll \
        --out   tools/inverse_targets_export/biomech_inverse_targets.json \
        --assets android/MyoHID/app/src/main/assets/biomech_inverse_targets.json

KINEMATIC MAPPING (per movement joint, from rest = qpos0, which is all-zero here)
    qpos_j(level) = level * posture_excursion_j          # absolute joint coord
    qvel_j(rate)  = rate  * velocity_excursion_j          # constant-rate: qacc = 0
where posture_excursion_j is the signed joint displacement at level 1 (toward the
movement's posture end) and velocity_excursion_j is the joint velocity at rate 1.
For all movements EXCEPT finger extension these point the same way. For finger
EXTENSION (index/middle/ring/little_ext) myoHand's rest sits at the extension
limit (range[0]=0) so pure extension has no room; per the chosen design the
posture is anchored FLEXED (posture_excursion = +flexion range) and the velocity
points toward EXTENSION (velocity_excursion negative). This yields EDC/EIP-
dominant, correct-sign extensor targets. Consequence (accepted): finger
index_ext[L][+rate] equals index_flex[L][-rate] -- the flex/ext pair shares its
DOF axis.

MOVEMENT -> JOINT MAPPING lives HERE (the app is joint-agnostic). Directions are
EMPIRICALLY VERIFIED from tendon-shortening (see diag_length.py), not guessed --
notably wrist "deviation" +qpos = RADIAL, and the thumb is sign-inconsistent
across its own joints (cmc +=flexion, mp/ip +=extension).

Values in [0,1]; deterministic output (sorted movement keys, fixed float format,
no timestamps).
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from biomech_inverse import Runtime, BIO_OK, BIO_ERR_INFEASIBLE  # noqa: E402

LEVELS = [0.0, 0.25, 0.5, 0.75, 1.0]
RATES = [-2.0, -1.0, 0.0, 1.0, 2.0]  # signed d(level)/dt, level-units per second

# movement_id -> {joint_name: (posture_dir, vel_dir)}.
#   posture_dir: +1 => posture end is range[1], -1 => range[0]  (qpos at level 1)
#   vel_dir:     +1 => velocity toward range[1], -1 => toward range[0] (qvel at rate 1)
# For every movement except finger extension vel_dir == sign(posture end). Finger
# extension anchors the posture FLEXED (posture_dir=+1) but drives velocity toward
# extension (vel_dir=-1). Magnitude of both excursions is |range end at posture_dir|.
FLEX_END = +1
EXT_END = -1
MOVEMENTS = {
    # thumb: cmc flexes toward +, mp/ip flex toward - (FPL shortens there)
    "thumb_flex":  {"cmc_flexion": (FLEX_END, +1), "mp_flexion": (EXT_END, -1), "ip_flexion": (EXT_END, -1)},
    "thumb_ext":   {"cmc_flexion": (EXT_END, -1), "mp_flexion": (FLEX_END, +1), "ip_flexion": (FLEX_END, +1)},
    # fingers: +qpos = flexion (range [0, 1.5708])
    "index_flex":  {"mcp2_flexion": (FLEX_END, +1), "pm2_flexion": (FLEX_END, +1), "md2_flexion": (FLEX_END, +1)},
    "middle_flex": {"mcp3_flexion": (FLEX_END, +1), "pm3_flexion": (FLEX_END, +1), "md3_flexion": (FLEX_END, +1)},
    "ring_flex":   {"mcp4_flexion": (FLEX_END, +1), "pm4_flexion": (FLEX_END, +1), "md4_flexion": (FLEX_END, +1)},
    "little_flex": {"mcp5_flexion": (FLEX_END, +1), "pm5_flexion": (FLEX_END, +1), "md5_flexion": (FLEX_END, +1)},
    # finger extension: posture anchored flexed, velocity toward extension
    "index_ext":   {"mcp2_flexion": (FLEX_END, -1), "pm2_flexion": (FLEX_END, -1), "md2_flexion": (FLEX_END, -1)},
    "middle_ext":  {"mcp3_flexion": (FLEX_END, -1), "pm3_flexion": (FLEX_END, -1), "md3_flexion": (FLEX_END, -1)},
    "ring_ext":    {"mcp4_flexion": (FLEX_END, -1), "pm4_flexion": (FLEX_END, -1), "md4_flexion": (FLEX_END, -1)},
    "little_ext":  {"mcp5_flexion": (FLEX_END, -1), "pm5_flexion": (FLEX_END, -1), "md5_flexion": (FLEX_END, -1)},
    # wrist
    "wrist_flex":   {"flexion": (FLEX_END, +1)},
    "wrist_ext":    {"flexion": (EXT_END, -1)},
    "wrist_radial": {"deviation": (FLEX_END, +1)},  # +qpos = radial (verified)
    "wrist_ulnar":  {"deviation": (EXT_END, -1)},
}

SCHEMA_MOVEMENT_IDS = sorted(MOVEMENTS.keys())
assert len(SCHEMA_MOVEMENT_IDS) == 14


def fmt(x: float) -> float:
    x = max(0.0, min(1.0, float(x)))
    r = round(x, 6)
    return 0.0 if r == 0.0 else r


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", required=True)
    ap.add_argument("--dll", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--model-id", default="myoHand",
                    help="model_id written to JSON (the runtime manifest reports a "
                         "generic id, so the schema value is set explicitly)")
    ap.add_argument("--assets", default=None,
                    help="optional path to also copy the result into (app assets)")
    args = ap.parse_args()

    rt = Runtime(args.model, args.dll)
    if rt.abi_version != 0x000400:
        print(f"WARNING: DLL ABI is 0x{rt.abi_version:06x}, expected 0x000400")
    print(f"loaded {args.model_id}  build={rt.build_string}  nu={rt.nu}")

    jname2idx = {j["name"]: j["index"] for j in rt.joints}
    jrange = {j["name"]: j["range"] for j in rt.joints}
    jqadr = {j["name"]: j["qposadr"] for j in rt.joints}
    jdadr = {j["name"]: j["dofadr"] for j in rt.joints}
    nq = rt.manifest["counts"]["nq"]
    nv = rt.manifest["counts"]["nv"]

    for mv, jmap in MOVEMENTS.items():
        for jn in jmap:
            if jn not in jname2idx:
                raise SystemExit(f"movement {mv}: joint '{jn}' not in model")

    infeasible = []   # (mv, level, rate)
    saturated = []    # (mv, level, rate) where any channel hit 1.0

    def excursions(jmap):
        """Return {qposadr: posture_excursion, dofadr: velocity_excursion} pieces."""
        out = []
        for jn, (posture_dir, vel_dir) in jmap.items():
            lo, hi = jrange[jn]
            posture_excursion = hi if posture_dir > 0 else lo   # rest = 0
            mag = abs(posture_excursion)
            velocity_excursion = vel_dir * mag
            out.append((jqadr[jn], jdadr[jn], posture_excursion, velocity_excursion))
        return out

    def solve_state(qpos, qvel, tag):
        rc, act = rt.inverse(qpos, qvel, None)  # qacc = 0 (constant-rate)
        if rc == BIO_ERR_INFEASIBLE:
            infeasible.append(tag)
        elif rc != BIO_OK:
            raise SystemExit(f"{tag}: inverse failed rc={rc} ({rt.status_string(rc)})")
        v = [fmt(x) for x in act]
        if any(x >= 0.999999 for x in v):
            saturated.append(tag)
        return v

    # rest: quasi-static neutral hold (qpos0, qvel = 0).
    rest = solve_state([0.0] * nq, [0.0] * nv, "rest")

    movements_out = {}
    for mv in SCHEMA_MOVEMENT_IDS:
        exc = excursions(MOVEMENTS[mv])
        by_level = []
        for level in LEVELS:
            by_rate = []
            for rate in RATES:
                qpos = [0.0] * nq
                qvel = [0.0] * nv
                for qadr, dadr, p_exc, v_exc in exc:
                    qpos[qadr] = level * p_exc
                    qvel[dadr] = rate * v_exc
                by_rate.append(solve_state(qpos, qvel, f"{mv}@L{level}/R{rate:+.0f}"))
            by_level.append(by_rate)
        movements_out[mv] = by_level

    out = {
        "schema_version": 2,
        "model_id": args.model_id,
        "levels": LEVELS,
        "rates": RATES,
        "channels": list(rt.channels),
        "rest": rest,
        "movements": {mv: movements_out[mv] for mv in SCHEMA_MOVEMENT_IDS},
    }

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "w", encoding="utf-8", newline="\n") as f:
        json.dump(out, f, indent=2, sort_keys=False)
        f.write("\n")
    print(f"wrote {args.out}")

    if args.assets:
        os.makedirs(os.path.dirname(os.path.abspath(args.assets)), exist_ok=True)
        shutil.copyfile(args.out, args.assets)
        print(f"copied -> {args.assets}")

    n = len(SCHEMA_MOVEMENT_IDS) * len(LEVELS) * len(RATES)
    print(f"\nsolved {n} movement cells + 1 rest")
    print(f"rest: max={max(rest):.3f} sum={sum(rest):.3f} top={_top(rest, rt.channels)}")
    print(f"INFEASIBLE (best-effort written): {len(infeasible)}/{n + 1} solves "
          f"(mild residual localized to mp_flexion + fast-rate saturation; see README)")
    print(f"SATURATED (>=1 channel at 1.0): {len(saturated)} cells "
          f"(fast-rate force-velocity saturation)")
    rt.close()
    return 0


def _top(vec, names, k=4):
    order = sorted(range(len(vec)), key=lambda i: -vec[i])[:k]
    return ", ".join(f"{names[i]}={vec[i]:.3f}" for i in order if vec[i] > 1e-3)


if __name__ == "__main__":
    raise SystemExit(main())
