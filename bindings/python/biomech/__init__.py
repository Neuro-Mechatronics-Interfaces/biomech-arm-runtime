"""Minimal ctypes binding for the biomech C ABI (bindings are a replaceable
layer; the C ABI is the stable product).

This mirrors include/biomech/biomech_api.h. Struct field order and types MUST
stay in sync with that header. Load the DLL and drive the runtime from Python for
tooling, replay, and analysis -- NOT for the timing-critical path.

Example:
    from biomech import Runtime, ClampPolicy, MissingPolicy
    rt = Runtime("models/packaged/myoElbow/model.xml")
    print(rt.manifest())
    rt.submit(seq=1, excitation=[0.1]*rt.channel_count)
    st = rt.poll()
    print(st.sim_time_s, st.qpos[:3])
    rt.close()
"""
from __future__ import annotations

import ctypes as C
import json
import os
from enum import IntEnum

ABI_MAJOR = 0


class ClampPolicy(IntEnum):
    TO_RANGE = 0
    REJECT_FRAME = 1


class MissingPolicy(IntEnum):
    HOLD_THEN_DECAY = 0
    HOLD = 1
    DECAY = 2
    ZERO = 3


class _Config(C.Structure):
    _fields_ = [
        ("struct_size", C.c_uint32),
        ("abi_version_major", C.c_uint32),
        ("model_xml_path", C.c_char_p),
        ("model_mjb_path", C.c_char_p),
        ("physics_timestep_s", C.c_double),
        ("substeps_per_frame", C.c_uint32),
        ("clamp_policy", C.c_int),
        ("missing_input_policy", C.c_int),
        ("missing_grace_ms", C.c_double),
        ("missing_decay_tau_ms", C.c_double),
        ("stale_threshold_ms", C.c_double),
        ("start_running", C.c_uint32),
        ("emit_qacc", C.c_uint32),
        ("reserved", C.c_uint32 * 8),
    ]


class _ActivationFrame(C.Structure):
    _fields_ = [
        ("sequence", C.c_uint64),
        ("source_time_ns", C.c_int64),
        ("channel_count", C.c_uint32),
        ("_pad", C.c_uint32),
        ("excitation", C.POINTER(C.c_float)),
        ("validity_mask", C.POINTER(C.c_uint8)),
    ]


def _arr(dt, name):
    return [(name, C.POINTER(dt)), (name + "_count", C.c_uint32)]


class _StateFrame(C.Structure):
    _fields_ = (
        [
            ("struct_size", C.c_uint32),
            ("flags", C.c_uint32),
            ("applied_sequence", C.c_uint64),
            ("input_source_time_ns", C.c_int64),
            ("applied_wall_ns", C.c_int64),
            ("sim_time_ns", C.c_int64),
            ("sim_time_s", C.c_double),
            ("produced_wall_ns", C.c_int64),
            ("input_age_ns", C.c_int64),
            ("frame_index", C.c_uint64),
            ("dropped_input_count", C.c_uint64),
            ("output_overrun_count", C.c_uint64),
            ("deadline_miss_count", C.c_uint64),
            ("numerical_warning_count", C.c_uint64),
        ]
        + _arr(C.c_double, "qpos")
        + _arr(C.c_double, "qvel")
        + _arr(C.c_double, "qacc")
        + _arr(C.c_float, "ctrl")
        + _arr(C.c_double, "act")
        + _arr(C.c_double, "actuator_force")
        + _arr(C.c_double, "qfrc_actuator")
        + _arr(C.c_double, "ten_length")
        + _arr(C.c_double, "ten_velocity")
        + _arr(C.c_double, "site_pose")
        + _arr(C.c_double, "site_vel")
        + _arr(C.c_double, "contact_force")
        + _arr(C.c_double, "sensordata")
    )


def _tolist(ptr, n):
    return [ptr[i] for i in range(n)] if n and ptr else []


class State:
    """A copied-out snapshot (safe to keep; does not borrow DLL memory)."""

    def __init__(self, sf: _StateFrame):
        self.flags = sf.flags
        self.frame_index = sf.frame_index
        self.applied_sequence = sf.applied_sequence
        self.sim_time_s = sf.sim_time_s
        self.input_age_ns = sf.input_age_ns
        self.dropped_input_count = sf.dropped_input_count
        self.output_overrun_count = sf.output_overrun_count
        self.deadline_miss_count = sf.deadline_miss_count
        self.numerical_warning_count = sf.numerical_warning_count
        self.qpos = _tolist(sf.qpos, sf.qpos_count)
        self.qvel = _tolist(sf.qvel, sf.qvel_count)
        self.ctrl = _tolist(sf.ctrl, sf.ctrl_count)
        self.act = _tolist(sf.act, sf.act_count)
        self.actuator_force = _tolist(sf.actuator_force, sf.actuator_force_count)
        self.site_pose = _tolist(sf.site_pose, sf.site_pose_count)
        self.contact_force = _tolist(sf.contact_force, sf.contact_force_count)


def _load_library(path: str | None) -> C.CDLL:
    if path is None:
        path = os.environ.get("BIOMECH_DLL", "biomech.dll")
    return C.CDLL(path)


class Runtime:
    def __init__(self, model_path: str, *, dll: str | None = None,
                 substeps: int = 5, timestep_s: float = 0.0,
                 clamp: ClampPolicy = ClampPolicy.TO_RANGE,
                 missing: MissingPolicy = MissingPolicy.HOLD_THEN_DECAY,
                 start_running: bool = True, emit_qacc: bool = False):
        self._lib = _load_library(dll)
        self._bind()
        cfg = _Config()
        C.memset(C.byref(cfg), 0, C.sizeof(cfg))
        cfg.struct_size = C.sizeof(cfg)
        cfg.abi_version_major = ABI_MAJOR
        enc = model_path.encode("utf-8")
        if model_path.endswith(".mjb"):
            cfg.model_mjb_path = enc
        else:
            cfg.model_xml_path = enc
        cfg.physics_timestep_s = timestep_s
        cfg.substeps_per_frame = substeps
        cfg.clamp_policy = int(clamp)
        cfg.missing_input_policy = int(missing)
        cfg.start_running = 1 if start_running else 0
        cfg.emit_qacc = 1 if emit_qacc else 0
        self._cfg = cfg  # keep alive (holds the path buffers)

        status = C.c_int(0)
        self._h = self._lib.bio_create(C.byref(cfg), C.byref(status))
        if not self._h:
            raise RuntimeError(f"bio_create failed: status={status.value}")
        self._manifest = json.loads(self.manifest())
        self.channel_count = len(self._manifest["activation_channels"])

    def _bind(self):
        L = self._lib
        L.bio_create.restype = C.c_void_p
        L.bio_create.argtypes = [C.POINTER(_Config), C.POINTER(C.c_int)]
        L.bio_get_manifest.restype = C.c_int
        L.bio_get_manifest.argtypes = [C.c_void_p, C.c_char_p, C.POINTER(C.c_size_t)]
        L.bio_submit_activation.restype = C.c_int
        L.bio_submit_activation.argtypes = [C.c_void_p, C.POINTER(_ActivationFrame)]
        L.bio_poll_state.restype = C.c_int
        L.bio_poll_state.argtypes = [C.c_void_p, C.POINTER(_StateFrame)]
        L.bio_destroy.restype = None
        L.bio_destroy.argtypes = [C.c_void_p]

    def manifest(self) -> str:
        size = C.c_size_t(0)
        self._lib.bio_get_manifest(self._h, None, C.byref(size))
        buf = C.create_string_buffer(size.value)
        self._lib.bio_get_manifest(self._h, buf, C.byref(size))
        return buf.value.decode("utf-8")

    def submit(self, seq: int, excitation, source_time_ns: int = 0) -> int:
        n = len(excitation)
        arr = (C.c_float * n)(*[float(x) for x in excitation])
        af = _ActivationFrame()
        af.sequence = seq
        af.source_time_ns = source_time_ns
        af.channel_count = n
        af.excitation = arr
        af.validity_mask = None
        return self._lib.bio_submit_activation(self._h, C.byref(af))

    def poll(self) -> State | None:
        sf = _StateFrame()
        sf.struct_size = C.sizeof(sf)
        rc = self._lib.bio_poll_state(self._h, C.byref(sf))
        if rc != 0:
            return None
        return State(sf)

    def close(self):
        if getattr(self, "_h", None):
            self._lib.bio_destroy(self._h)
            self._h = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def __del__(self):
        self.close()
