"""Self-contained ctypes binding for the biomech C ABI, scoped to the offline
inverse-activation exporter.

Why a local binding instead of bindings/python/biomech: that shared binding is
stale for ABI 0.4.0 -- its BioConfig omits `activation_interval_s` (a double
inserted after physics_timestep_s) and `fusimotor_mode`, so although its total
struct size still happens to be 112 bytes, every field from substeps_per_frame
onward is at the WRONG offset for the 0.4.0 DLL (writing substeps=5 lands in the
low half of activation_interval_s, producing a denormal interval and a
BIO_ERR_INVALID_ARGUMENT at create). It also binds none of the inverse entry
points. Rather than perturb the shared binding, this exporter carries a correct,
minimal binding of exactly the surface it needs.

Layout mirrors include/biomech/biomech_api.h at ABI 0.4.0 (BioConfig == 112 B).
"""
from __future__ import annotations

import ctypes as C
import json
import os

ABI_MAJOR = 0
BIO_OK = 0
BIO_ERR_INFEASIBLE = -12


class _Config(C.Structure):
    # Must match BioConfig in biomech_api.h (ABI 0.4.0) field-for-field. ctypes
    # applies the platform C alignment rules, so the double after two ints gets
    # its natural 8-byte padding, giving the same 112-byte layout as the DLL.
    _fields_ = [
        ("struct_size", C.c_uint32),
        ("abi_version_major", C.c_uint32),
        ("model_xml_path", C.c_char_p),
        ("model_mjb_path", C.c_char_p),
        ("physics_timestep_s", C.c_double),
        ("activation_interval_s", C.c_double),
        ("substeps_per_frame", C.c_uint32),
        ("clamp_policy", C.c_int),
        ("missing_input_policy", C.c_int),
        ("missing_grace_ms", C.c_double),
        ("missing_decay_tau_ms", C.c_double),
        ("stale_threshold_ms", C.c_double),
        ("start_running", C.c_uint32),
        ("emit_qacc", C.c_uint32),
        ("fusimotor_mode", C.c_uint32),
        ("reserved", C.c_uint32 * 5),
    ]


class Runtime:
    """Loads the biomech DLL and drives ONLY the control-plane surface the
    exporter needs: manifest read + the ABI-0.4.0 inverse solves. It never steps
    the forward simulation (created paused), so no sim thread runs."""

    def __init__(self, model_path: str, dll_path: str):
        dll_dir = os.path.dirname(os.path.abspath(dll_path))
        # mujoco.dll sits next to biomech.dll; make it discoverable.
        os.add_dll_directory(dll_dir)
        self._lib = C.CDLL(os.path.abspath(dll_path))
        self._bind()

        v = self._lib.bio_abi_version()
        if (v >> 16) != ABI_MAJOR:
            raise RuntimeError(f"ABI major mismatch: DLL reports 0x{v:06x}")
        self.abi_version = v
        self.build_string = self._lib.bio_build_string().decode("utf-8")

        cfg = _Config()
        C.memset(C.byref(cfg), 0, C.sizeof(cfg))
        cfg.struct_size = C.sizeof(cfg)
        cfg.abi_version_major = ABI_MAJOR
        enc = os.path.abspath(model_path).encode("utf-8")
        if model_path.endswith(".mjb"):
            cfg.model_mjb_path = enc
        else:
            cfg.model_xml_path = enc
        # Everything else left at 0: default 10 ms interval, paused (start_running
        # = 0 -> no forward sim thread), fusimotor off. The inverse solves run on
        # a dedicated scratch mjData under the sim mutex regardless of run state.
        self._cfg = cfg  # keep alive; holds the path buffer

        status = C.c_int(0)
        self._h = self._lib.bio_create(C.byref(cfg), C.byref(status))
        if not self._h:
            raise RuntimeError(
                f"bio_create failed: status={status.value} "
                f"({self.status_string(status.value)})"
            )

        self.manifest = json.loads(self._manifest_json())
        chans = self.manifest["activation_channels"]
        self.channels = [c if isinstance(c, str) else c["name"] for c in chans]
        self.nu = len(self.channels)
        self.joints = self.manifest["joints"]

    def _bind(self):
        L = self._lib
        L.bio_abi_version.restype = C.c_uint32
        L.bio_build_string.restype = C.c_char_p
        L.bio_status_string.restype = C.c_char_p
        L.bio_status_string.argtypes = [C.c_int]
        L.bio_create.restype = C.c_void_p
        L.bio_create.argtypes = [C.POINTER(_Config), C.POINTER(C.c_int)]
        L.bio_get_manifest.restype = C.c_int
        L.bio_get_manifest.argtypes = [C.c_void_p, C.c_char_p, C.POINTER(C.c_size_t)]
        L.bio_destroy.restype = None
        L.bio_destroy.argtypes = [C.c_void_p]
        L.bio_inverse_activation_for_joints.restype = C.c_int
        L.bio_inverse_activation_for_joints.argtypes = [
            C.c_void_p,
            C.POINTER(C.c_uint32),  # joint_index
            C.POINTER(C.c_double),  # value
            C.c_uint32,             # count
            C.c_int,                # normalized
            C.POINTER(C.c_double),  # out_activation
            C.c_uint32,             # nu
        ]
        L.bio_inverse_activation.restype = C.c_int
        L.bio_inverse_activation.argtypes = [
            C.c_void_p,
            C.POINTER(C.c_double),  # qpos
            C.c_uint32,             # nq
            C.POINTER(C.c_double),  # qvel or NULL
            C.POINTER(C.c_double),  # qacc or NULL
            C.c_uint32,             # nv
            C.POINTER(C.c_double),  # out
            C.c_uint32,             # nu
        ]
        L.bio_set_gravity.restype = C.c_int
        L.bio_set_gravity.argtypes = [C.c_void_p, C.POINTER(C.c_double)]
        # ABI minor 5: torque-target static optimization
        L.bio_solve_activation_for_generalized_force.restype = C.c_int
        L.bio_solve_activation_for_generalized_force.argtypes = [
            C.c_void_p,
            C.POINTER(C.c_double),  # qpos
            C.c_uint32,             # nq
            C.POINTER(C.c_double),  # qfrc
            C.c_uint32,             # nv
            C.POINTER(C.c_double),  # out
            C.c_uint32,             # nu
            C.POINTER(C.c_double),  # activation_weights or NULL
            C.POINTER(C.c_uint8),   # constrained_dofs or NULL
        ]
        L.bio_bias_force.restype = C.c_int
        L.bio_bias_force.argtypes = [
            C.c_void_p, C.POINTER(C.c_double), C.c_uint32, C.POINTER(C.c_double), C.c_uint32,
        ]

    def status_string(self, status: int) -> str:
        return self._lib.bio_status_string(status).decode("utf-8")

    def _manifest_json(self) -> str:
        size = C.c_size_t(0)
        self._lib.bio_get_manifest(self._h, None, C.byref(size))
        buf = C.create_string_buffer(size.value)
        self._lib.bio_get_manifest(self._h, buf, C.byref(size))
        return buf.value.decode("utf-8")

    def inverse_for_joints(self, joint_values, normalized=False):
        """joint_values: list of (joint_index, absolute-or-normalized value).
        Returns (status, activation-list-of-len-nu). On BIO_ERR_INFEASIBLE the
        best-effort clamped activation is still returned (never a silent clamp)."""
        n = len(joint_values)
        idx = (C.c_uint32 * n)(*[int(j) for j, _ in joint_values]) if n else None
        val = (C.c_double * n)(*[float(v) for _, v in joint_values]) if n else None
        out = (C.c_double * self.nu)()
        rc = self._lib.bio_inverse_activation_for_joints(
            self._h, idx, val, n, 1 if normalized else 0, out, self.nu
        )
        return rc, list(out)

    def inverse(self, qpos, qvel=None, qacc=None):
        nq = len(qpos)
        nv = self.manifest["counts"]["nv"]
        qp = (C.c_double * nq)(*[float(x) for x in qpos])
        qv = (C.c_double * len(qvel))(*[float(x) for x in qvel]) if qvel else None
        qa = (C.c_double * len(qacc))(*[float(x) for x in qacc]) if qacc else None
        out = (C.c_double * self.nu)()
        rc = self._lib.bio_inverse_activation(self._h, qp, nq, qv, qa, nv, out, self.nu)
        return rc, list(out)

    def set_gravity(self, g):
        arr = (C.c_double * 3)(*[float(x) for x in g])
        return self._lib.bio_set_gravity(self._h, arr)

    def solve_for_generalized_force(self, qpos, qfrc, weights=None, constrained_dofs=None):
        """Isometric static-opt for a caller-supplied generalized-force RHS (ABI
        minor 5). `weights` (len nu, or None) is the per-actuator redundancy cost
        (None => uniform). `constrained_dofs` (len nv of 0/1, or None) selects which
        DOFs the target is enforced on (None => all). Returns (status, activation)."""
        nq = len(qpos)
        nv = self.manifest["counts"]["nv"]
        qp = (C.c_double * nq)(*[float(x) for x in qpos])
        qf = (C.c_double * len(qfrc))(*[float(x) for x in qfrc])
        out = (C.c_double * self.nu)()
        w = (C.c_double * self.nu)(*[float(x) for x in weights]) if weights is not None else None
        cd = ((C.c_uint8 * nv)(*[1 if x else 0 for x in constrained_dofs])
              if constrained_dofs is not None else None)
        rc = self._lib.bio_solve_activation_for_generalized_force(
            self._h, qp, nq, qf, nv, out, self.nu, w, cd)
        return rc, list(out)

    def bias_force(self, qpos):
        """Gravity+passive hold torque at qpos (ABI minor 5). Returns (status, nv-list)."""
        nq = len(qpos)
        nv = self.manifest["counts"]["nv"]
        qp = (C.c_double * nq)(*[float(x) for x in qpos])
        out = (C.c_double * nv)()
        rc = self._lib.bio_bias_force(self._h, qp, nq, out, nv)
        return rc, list(out)

    def close(self):
        if getattr(self, "_h", None):
            self._lib.bio_destroy(self._h)
            self._h = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
