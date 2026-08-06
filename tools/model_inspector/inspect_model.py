#!/usr/bin/env python3
"""Inspect a MuJoCo/MyoSuite model: list actuators, joints, tendons, sites, and
sensors with indices, so activation channels and state fields can be understood
before packaging.

Uses the current official `mujoco` package (NOT mujoco-py). Purely a tooling
script; it is never part of the timing-critical runtime.

Usage:
    python inspect_model.py path/to/model.xml
    python inspect_model.py path/to/model.mjb --json
"""
from __future__ import annotations

import argparse
import json
import sys


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("model", help="path to an MJCF .xml or compiled .mjb")
    ap.add_argument("--json", action="store_true", help="emit machine-readable JSON")
    args = ap.parse_args()

    try:
        import mujoco
    except ImportError:
        print(
            "The official 'mujoco' package is required "
            "(pip install mujoco==<pinned>; see versions.lock). "
            "Do NOT use mujoco-py.",
            file=sys.stderr,
        )
        return 1

    if args.model.endswith(".mjb"):
        model = mujoco.MjModel.from_binary_path(args.model)
    else:
        model = mujoco.MjModel.from_xml_path(args.model)

    def names(objtype, count):
        out = []
        for i in range(count):
            nm = mujoco.mj_id2name(model, objtype, i)
            out.append(nm if nm is not None else f"{objtype.name.lower()}_{i}")
        return out

    info = {
        "timestep_s": model.opt.timestep,
        "nq": model.nq,
        "nv": model.nv,
        "counts": {
            "actuators": model.nu,
            "actuator_act": model.na,
            "joints": model.njnt,
            "tendons": model.ntendon,
            "bodies": model.nbody,
            "geoms": model.ngeom,
            "sites": model.nsite,
            "sensordata": model.nsensordata,
            "keyframes": model.nkey,
        },
        "actuators": [
            {
                "index": i,
                "name": names(mujoco.mjtObj.mjOBJ_ACTUATOR, model.nu)[i],
                "ctrllimited": bool(model.actuator_ctrllimited[i]),
                "ctrlrange": list(model.actuator_ctrlrange[i]),
            }
            for i in range(model.nu)
        ],
        "joints": names(mujoco.mjtObj.mjOBJ_JOINT, model.njnt),
        "tendons": names(mujoco.mjtObj.mjOBJ_TENDON, model.ntendon),
        "sites": names(mujoco.mjtObj.mjOBJ_SITE, model.nsite),
    }

    if args.json:
        json.dump(info, sys.stdout, indent=2)
        print()
        return 0

    print(f"model: {args.model}")
    print(f"timestep: {info['timestep_s']} s   nq={info['nq']} nv={info['nv']}")
    for k, v in info["counts"].items():
        print(f"  {k:14s}: {v}")
    print("\nactuators (activation channels):")
    for a in info["actuators"]:
        rng = a["ctrlrange"] if a["ctrllimited"] else "[0,1] (default)"
        print(f"  [{a['index']:3d}] {a['name']:<28s} ctrlrange={rng}")
    print("\nsites (Cartesian outputs):")
    for i, nm in enumerate(info["sites"]):
        print(f"  [{i:3d}] {nm}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
