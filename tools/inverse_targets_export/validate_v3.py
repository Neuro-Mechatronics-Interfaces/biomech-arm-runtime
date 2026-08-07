"""Validate the ABI-0.5.0 torque solve and settle the zero-at-rest question.
Cross-checks bias_force vs MuJoCo mj_inverse, consistency of the torque solve vs
the old inverse, and — critically — what solve(qfrc=0) returns at qpos0 (does
level 0 come out all-zero, or does the passive-bias term leave a baseline?)."""
import sys, os
import numpy as np
import mujoco
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from biomech_inverse import Runtime

XML = 'models/packaged/myoHand/model/model.xml'
DLL = 'build/windows-prebuilt-release-msvc/bin/biomech.dll'

rt = Runtime(XML, DLL)
print("build:", rt.build_string, "abi=0x%06x" % rt.abi_version)
nq = rt.manifest["counts"]["nq"]; nv = rt.manifest["counts"]["nv"]
ch = rt.channels

m = mujoco.MjModel.from_xml_path(XML)
d = mujoco.MjData(m)
q0 = list(m.qpos0)


def top(a, k=6):
    o = sorted(range(len(a)), key=lambda i: -abs(a[i]))[:k]
    return ", ".join(f"{ch[i]}={a[i]:+.3f}" for i in o if abs(a[i]) > 1e-3)


# 1) bias_force(qpos0) vs MuJoCo mj_inverse qfrc_inverse
mujoco.mj_resetData(m, d); d.qpos[:] = q0; d.qvel[:] = 0; d.qacc[:] = 0
mujoco.mj_inverse(m, d)
ref_bias = d.qfrc_inverse.copy()
rc, bias = rt.bias_force(q0)
bias = np.array(bias)
print(f"\n[1] bias_force rc={rc}  max|abi-ref|={np.max(np.abs(bias-ref_bias)):.2e}  "
      f"||bias||={np.linalg.norm(bias):.4f}")

# 2) solve(qpos0, qfrc=bias) should match bio_inverse(qpos0) (same RHS = qfrc_inverse)
rc_a, a_torque = rt.solve_for_generalized_force(q0, list(bias))
rc_b, a_inv = rt.inverse(q0)  # quasi-static inverse, rhs = qfrc_inverse
d1 = np.max(np.abs(np.array(a_torque) - np.array(a_inv)))
print(f"[2] solve(q0,bias) vs inverse(q0): rc={rc_a}/{rc_b} max|d|={d1:.2e}  (should ~0)")

# 3) THE key question: solve(qpos0, qfrc=0) -- is level 0 all-zero?
rc0, a0 = rt.solve_for_generalized_force(q0, [0.0] * nv)
a0 = np.array(a0)
print(f"[3] solve(q0, qfrc=0): rc={rc0}  max={a0.max():.3f} sum={a0.sum():.3f}")
print(f"    top: {top(a0)}")
print("    => if nonzero, level 0 is NOT auto-zero at qpos0 (passive-bias baseline);"
      " use delta = solve(tau) - solve(0), or a bias-free neutral posture.")
rt.close()
