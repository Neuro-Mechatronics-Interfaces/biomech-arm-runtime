"""Export biomech_inverse_targets.json (schema v3, isometric TORQUE targets) by
running the ABI-0.5.0 static-optimization solve of a real MuJoCo build offline.

WHY torque, not posture/motion (supersedes v1 posture and v2 rate exports): the
consumer regresses EMG -> muscle activation, and sEMG amplitude tracks joint
TORQUE, not joint angle. Holding/moving a finger in free space needs almost no
force (v1/v2 were degenerate / co-contracted / saturated). Producing a flexion
torque REQUIRES flexors; the minimum-effort static-optimization solution carries
no antagonist co-contraction; and it is isometric, so there is no velocity axis
and no force-velocity saturation. Result: agonist-dominant, flex/ext-separable,
graded, zero-at-rest targets.

METHOD (per movement m, torque level in [0, .25, .5, .75, 1]):
  1. Neutral posture qpos = rest keyframe (qpos0 for myoHand; no keyframe).
  2. Target VOLUNTARY generalized force qfrc_target = level * scale_m * tau_dir_m,
     where tau_dir_m is the (unit) generalized force the movement's AGONIST muscles
     produce at the neutral posture, restricted to the movement's own joints:
         tau_dir_m = normalize( sum_{a in agonists} moment_a * gain_a )  on those DOFs
     This is the isometric joint torque characteristic of the movement (e.g. index
     flexion = the torque FDS2+FDP2 make). It is muscle-consistent, so its SIGN is
     correct by construction and, unlike a fingertip endpoint force, it does not
     force antagonist co-contraction from multi-joint coupling. (An endpoint force
     J(tip)^T*F was tried first; for the index the FDP joint-coupling made the
     min-effort solve co-contract EIP/EDC regardless of the force sign.)
  3. Only the movement's own joints are CONSTRAINED (bio_..._constrained_dofs); the
     wrist / forearm are left FREE so a multi-joint muscle's proximal moment is not
     cancelled by spurious wrist co-contraction (critical for the thumb: FPL/EPL
     have larger wrist than thumb moment arms).
  4. Intrinsic hand muscles (interossei / lumbricals / opponens) are WEIGHTED HIGH
     (bio_..._activation_weights) so the torque resolves onto the observable
     EXTRINSIC (forearm) muscles -- surface EMG cannot see the intrinsics.
  5. Gravity / passive are NOT added to the target (voluntary, zero-at-rest). The
     static-opt's b carries the muscle passive-bias term, so at qpos0 solve(qfrc=0)
     is a nonzero passive-cancellation baseline (EDC2~0.66); we target ACTIVE force
     only by passing qfrc = tau + p where p[dof] = sum_i moment_i,dof*muscle_bias_i,
     so the solver's internal b = (tau+p) - p = tau. Then level 0 -> all-zero.
  6. activation = bio_solve_activation_for_generalized_force(neutral, tau+p, w, cd).
  7. scale_m tuned so the full-level peak over all channels is strong-but-
     unsaturated (~0.9); few/no channels pinned at 1.0.

Uses the biomech DLL (ctypes) for the solve and mujoco-python for the moment /
passive-force construction (dev dep). Deterministic output.

    python export_inverse_targets.py \
        --model models/packaged/myoHand/model/model.xml \
        --dll   build/windows-prebuilt-release-msvc/bin/biomech.dll \
        --out   <path>/biomech_inverse_targets.json [--assets <app assets path>]
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import sys

import numpy as np
import mujoco

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from biomech_inverse import Runtime, BIO_OK, BIO_ERR_INFEASIBLE  # noqa: E402

LEVELS = [0.0, 0.25, 0.5, 0.75, 1.0]
TARGET_PEAK = 0.9    # tune scale_m so the full-level peak over ALL channels ~ this
                     # (keeps agonists strong while pinning nothing at 1.0)

# Joints each digit movement constrains (its own DOFs; all others left free). Only
# the joint IDENTITIES matter now -- the target direction comes from the agonist
# moments, not an assumed per-joint sign. Thumb uses MP + IP only (the FPL/EPL/EPB
# axis); the CMC is dropped because APL/abductors live there and would dominate.
DIGIT_JOINTS = {
    "thumb":  ["mp_flexion", "ip_flexion"],
    "index":  ["mcp2_flexion", "pm2_flexion", "md2_flexion"],
    "middle": ["mcp3_flexion", "pm3_flexion", "md3_flexion"],
    "ring":   ["mcp4_flexion", "pm4_flexion", "md4_flexion"],
    "little": ["mcp5_flexion", "pm5_flexion", "md5_flexion"],
}
# movement -> (kind, spec, agonists). Agonists drive the empirical sign choice and
# the eval. Digit movements share their digit's joint axis; flex/ext differ only in
# the torque SIGN (picked to recruit the listed agonists).
MOVEMENTS = {
    "thumb_flex":   ("digit", "thumb",  ["FPL", "OP"]),
    "thumb_ext":    ("digit", "thumb",  ["EPL", "EPB", "APL"]),
    "index_flex":   ("digit", "index",  ["FDS2", "FDP2"]),
    "index_ext":    ("digit", "index",  ["EDC2", "EIP"]),
    "middle_flex":  ("digit", "middle", ["FDS3", "FDP3"]),
    "middle_ext":   ("digit", "middle", ["EDC3"]),
    "ring_flex":    ("digit", "ring",   ["FDS4", "FDP4"]),
    "ring_ext":     ("digit", "ring",   ["EDC4"]),
    "little_flex":  ("digit", "little", ["FDS5", "FDP5"]),
    "little_ext":   ("digit", "little", ["EDC5", "EDM"]),
    "wrist_flex":   ("wrist", "flexion",   ["FCR", "FCU", "PL"]),
    "wrist_ext":    ("wrist", "flexion",   ["ECRL", "ECRB", "ECU"]),
    "wrist_radial": ("wrist", "deviation", ["ECRL", "FCR", "ECRB"]),
    "wrist_ulnar":  ("wrist", "deviation", ["FCU", "ECU"]),
}
SCHEMA_MOVEMENT_IDS = sorted(MOVEMENTS.keys())
assert len(SCHEMA_MOVEMENT_IDS) == 14

# Intrinsic hand muscles: opponens, interossei (RI/UI), lumbricals (LU). Surface
# forearm EMG cannot observe these, so they must not be calibration targets. We
# weight them high in the redundancy objective so the required torque resolves onto
# the observable EXTRINSIC (forearm) muscles instead. NOT excluded outright: if a
# force component is ONLY producible by an intrinsic it still appears (rare here).
INTRINSIC = ({"OP"} | {f"RI{k}" for k in range(2, 6)}
             | {f"LU_RB{k}" for k in range(2, 6)} | {f"UI_UB{k}" for k in range(2, 6)})
INTRINSIC_WEIGHT = 1.0e6


def fmt(x):
    x = max(0.0, min(1.0, float(x)))
    r = round(x, 6)
    return 0.0 if r == 0.0 else r


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", required=True)
    ap.add_argument("--dll", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--model-id", default="myoHand")
    ap.add_argument("--assets", default=None)
    args = ap.parse_args()

    rt = Runtime(args.model, args.dll)
    if rt.abi_version < 0x000500:
        raise SystemExit(f"DLL ABI 0x{rt.abi_version:06x} < 0x000500; "
                         f"rebuild with bio_solve_activation_for_generalized_force")
    print(f"loaded {args.model_id}  build={rt.build_string}  nu={rt.nu}")
    ch = rt.channels
    ci = {n: i for i, n in enumerate(ch)}
    nv = rt.manifest["counts"]["nv"]

    m = mujoco.MjModel.from_xml_path(args.model)
    d = mujoco.MjData(m)
    jn = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j): j for j in range(m.njnt)}
    neutral = list(m.qpos0)

    # p[dof] = sum_i moment_i,dof * muscle_bias_i at the neutral posture. Adding p to
    # the target makes the solver's internal b == tau (active-only), so level 0 -> 0.
    mujoco.mj_resetData(m, d); d.qpos[:] = neutral; d.qvel[:] = 0; d.qacc[:] = 0
    mujoco.mj_inverse(m, d)
    moment = np.zeros((m.nu, m.nv))
    mujoco.mju_sparse2dense(moment, d.actuator_moment, d.moment_rownnz,
                            d.moment_rowadr, d.moment_colind)
    # p[dof] = sum_i moment_i,dof * bias_i (passive), and A[dof,i] = moment_i,dof *
    # gain_i (the generalized force actuator i makes at activation 1). A's agonist
    # columns give each movement's characteristic torque direction.
    p = np.zeros(m.nv)
    A = np.zeros((m.nv, m.nu))
    for i in range(m.nu):
        lr = m.actuator_lengthrange[i].reshape(2, 1)
        acc0 = float(m.actuator_acc0[i])
        length = float(d.actuator_length[i])
        vel = float(d.actuator_velocity[i])
        if m.actuator_gaintype[i] == mujoco.mjtGain.mjGAIN_MUSCLE:
            gain = mujoco.mju_muscleGain(length, vel, lr, acc0, m.actuator_gainprm[i][:9].reshape(9, 1))
        else:
            gain = m.actuator_gainprm[i][0]
        if m.actuator_biastype[i] == mujoco.mjtBias.mjBIAS_MUSCLE:
            bias = mujoco.mju_muscleBias(length, lr, acc0, m.actuator_biasprm[i][:9].reshape(9, 1))
        else:
            bias = 0.0
        p += moment[i, :] * bias
        A[:, i] = moment[i, :] * gain

    # Per-actuator redundancy cost: 1 for observable extrinsic muscles, high for
    # intrinsic hand muscles so their share of the torque moves onto the extrinsics.
    weights = [INTRINSIC_WEIGHT if c in INTRINSIC else 1.0 for c in ch]

    def solve(tau, cdofs):
        rc, a = rt.solve_for_generalized_force(neutral, list(np.asarray(tau) + p),
                                               weights, cdofs)
        return rc, np.array(a)

    def movement_dofs(kind, spec):
        """DOF indices the movement constrains (its own joints); the rest are free."""
        if kind == "digit":
            return [m.jnt_dofadr[jn[j]] for j in DIGIT_JOINTS[spec]]
        return [m.jnt_dofadr[jn[spec]]]

    def agonist_torque_dir(agonists, dofs):
        """Unit generalized force the agonists produce at neutral, on the movement's
        own DOFs (zero elsewhere). Correct sign by construction; matches the muscles'
        natural multi-joint torque distribution, so no antagonist co-contraction."""
        axis = np.zeros(m.nv)
        for a in agonists:
            if a in ci:
                for dof in dofs:
                    axis[dof] += A[dof, ci[a]]
        nrm = np.linalg.norm(axis)
        return axis / nrm if nrm > 0 else axis

    infeasible = []
    saturated = []
    scale_report = {}
    movements_out = {}

    for mv in SCHEMA_MOVEMENT_IDS:
        kind, spec, agonists = MOVEMENTS[mv]
        agi = [ci[a] for a in agonists if a in ci]
        dofs = movement_dofs(kind, spec)
        saxis = agonist_torque_dir(agonists, dofs)
        # constrain only this movement's own joints; leave wrist/forearm free so a
        # multi-joint muscle's proximal moment is not cancelled by co-contraction.
        cdofs = [0] * nv
        for dof in dofs:
            cdofs[dof] = 1

        # tune scale so the full-level peak over ALL channels ~ TARGET_PEAK
        #    (monotone in scale until saturation), so nothing pins at 1.0.
        lo, hi = 0.0, 200.0
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            peak = solve(mid * saxis, cdofs)[1].max()
            if peak < TARGET_PEAK:
                lo = mid
            else:
                hi = mid
        scale = 0.5 * (lo + hi)
        scale_report[mv] = ("tau_max[N*m]", scale)

        # 3) emit levels
        vecs = []
        for level in LEVELS:
            rc, a = solve(level * scale * saxis, cdofs)
            if rc == BIO_ERR_INFEASIBLE:
                infeasible.append(f"{mv}@{level}")
            elif rc != BIO_OK:
                raise SystemExit(f"{mv}@{level}: rc={rc} ({rt.status_string(rc)})")
            v = [fmt(x) for x in a]
            if any(x >= 0.999999 for x in v):
                saturated.append(f"{mv}@{level}")
            vecs.append(v)
        movements_out[mv] = vecs

    out = {
        "schema_version": 3,
        "target_kind": "torque_isometric",
        "model_id": args.model_id,
        "levels": LEVELS,
        "channels": list(ch),
        "rest": [0.0] * rt.nu,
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

    n = len(SCHEMA_MOVEMENT_IDS) * len(LEVELS)
    print(f"\nsolved {n} cells + zero rest")
    print("scales (peak agonist ~%.2f at level 1):" % TARGET_PEAK)
    for mv in SCHEMA_MOVEMENT_IDS:
        unit, s = scale_report[mv]
        print(f"  {mv:13} {unit:>12} = {s:7.2f}")
    print(f"INFEASIBLE (best-effort written): {len(infeasible)}/{n}")
    print(f"SATURATED (>=1 ch at 1.0): {len(saturated)}/{n}"
          + (f"  {saturated}" if saturated else ""))
    rt.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
