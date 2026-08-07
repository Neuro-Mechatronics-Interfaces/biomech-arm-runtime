"""Cross-validate the C-ABI inverse solve against an independent MuJoCo+numpy
reference. For a given posture we build A[dof,i]=moment*gain and
b[dof]=qfrc_inverse - sum moment*bias exactly as src/simulation/simulator.cpp does,
solve min sum a_i^2 s.t. A a = b, 0<=a<=1 with scipy/NNLS-free projected solve,
and compare to what bio_inverse_activation returns for the same qpos."""
import sys, os
import numpy as np
import mujoco
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from biomech_inverse import Runtime

XML = 'models/packaged/myoHand/model/model.xml'
DLL = 'build/windows-prebuilt-release-msvc/bin/biomech.dll'

m = mujoco.MjModel.from_xml_path(XML)
d = mujoco.MjData(m)
names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i) for i in range(m.nu)]


def build_Ab(qpos):
    mujoco.mj_resetData(m, d)
    d.qpos[:] = qpos
    d.qvel[:] = 0
    d.qacc[:] = 0
    mujoco.mj_inverse(m, d)
    moment = np.zeros((m.nu, m.nv))
    mujoco.mju_sparse2dense(moment, d.actuator_moment, d.moment_rownnz,
                            d.moment_rowadr, d.moment_colind)
    A = np.zeros((m.nv, m.nu))
    b = d.qfrc_inverse.copy()
    for i in range(m.nu):
        length = float(d.actuator_length[i]); vel = float(d.actuator_velocity[i])
        gp = m.actuator_gainprm[i]; bp = m.actuator_biasprm[i]
        lr = m.actuator_lengthrange[i]; acc0 = float(m.actuator_acc0[i])
        if m.actuator_gaintype[i] == mujoco.mjtGain.mjGAIN_MUSCLE:
            gain = mujoco.mju_muscleGain(length, vel, lr.reshape(2, 1), acc0, gp[:9].reshape(9, 1))
        else:
            gain = gp[0]
        if m.actuator_biastype[i] == mujoco.mjtBias.mjBIAS_MUSCLE:
            bias = mujoco.mju_muscleBias(length, lr.reshape(2, 1), acc0, bp[:9].reshape(9, 1))
        else:
            bias = 0.0
        for dof in range(m.nv):
            A[dof, i] = moment[i, dof] * gain
            b[dof] -= moment[i, dof] * bias
    return A, b


from scipy.optimize import lsq_linear


def solve_min_norm(A, b, eps=1e-9):
    """Gold-standard reference for the SAME objective the C++ solves:
    minimize ||A a - b||^2 + eps*||a||^2 s.t. 0<=a<=1. Implemented as bounded
    least-squares on the eps-augmented system [A; sqrt(eps) I] a = [b; 0]."""
    nu = A.shape[1]
    Aa = np.vstack([A, np.sqrt(eps) * np.eye(nu)])
    ba = np.concatenate([b, np.zeros(nu)])
    r = lsq_linear(Aa, ba, bounds=(0.0, 1.0), method='bvls', tol=1e-12)
    a = r.x
    resid = np.linalg.norm(A @ a - b)
    return a, resid


rt = Runtime(XML, DLL)
q0 = m.qpos0.copy()

for label, qpos in [("REST (qpos0)", q0)]:
    A, b = build_Ab(qpos)
    a_ref, resid_ref = solve_min_norm(A, b)
    rc, a_abi = rt.inverse([float(x) for x in qpos])  # quasi-static
    a_abi = np.array(a_abi)
    resid_abi = np.linalg.norm(A @ a_abi - b)
    print(f"== {label} ==  ||b||={np.linalg.norm(b):.4f}  abi_rc={rc}")
    print(f"   ref:  sum(a^2)={np.sum(a_ref**2):.4f} resid={resid_ref:.4f}")
    print(f"   abi:  sum(a^2)={np.sum(a_abi**2):.4f} resid={resid_abi:.4f}")
    order = np.argsort(-(a_ref + a_abi))[:8]
    print(f"   {'muscle':8} {'ref':>7} {'abi':>7}")
    for i in order:
        print(f"   {names[i]:8} {a_ref[i]:7.3f} {a_abi[i]:7.3f}")
    print(f"   max|ref-abi| = {np.max(np.abs(a_ref - a_abi)):.4f}")
rt.close()
