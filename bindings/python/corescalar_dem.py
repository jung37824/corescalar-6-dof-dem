"""
bindings/python/corescalar_dem.py
CoreScalar DEM Engine (cs_dem v1.0.0) — Official Python ctypes OEM Binding

Zero mandatory third-party dependencies (pure Python 3 stdlib + ctypes).
Optional zero-copy NumPy float64 ndarray interoperability when numpy is installed.
Wraps all 15 exported C ABI symbols across:
  - Tier 1  : libcs_dem_cpu.so / libcs_dem_lite.so (Deterministic Pure C99 FP64)
  - Tier 2A : libcs_dem_mt.so                      (Vertex-Colored Multi-Threaded FP64)
  - Tier 2B : libcs_dem_cuda_emu.so                (Strict IEEE-754 FP32 + FP64 Audit)
"""

from __future__ import annotations

import ctypes
import math
import os
import sys
from enum import IntEnum, IntFlag
from pathlib import Path
from typing import Optional, Sequence, Tuple, Union

try:
    import numpy as _np  # type: ignore
except ImportError:
    _np = None

# =========================================================================
# 1. ABI Constants & Unified CoreScalar Enums (exact match to cs_dem.h)
# =========================================================================
ABI_MAJOR = 1
ABI_MINOR = 0
ABI_PATCH = 0
ABI_VERSION = (ABI_MAJOR << 16) | (ABI_MINOR << 8) | ABI_PATCH
WORKSPACE_ALIGN = 64
CTX_MAGIC = 0x4353444D  # "CSDM"
MAX_CLUMP_SPHERES = 8
MAX_MATERIALS = 16
MAX_VORTICES = 16


class Status(IntEnum):
    OK = 0
    ERR_NULL_PTR = -1
    ERR_INVALID_ARG = -2
    ERR_ALIGN = -3
    ERR_WORKSPACE_SMALL = -4
    ERR_NOT_INITIALIZED = -5
    ERR_CAPACITY = -6
    ERR_UNCONVERGED = -7
    ERR_NUMERICAL = -8
    ERR_BACKEND_UNAVAILABLE = -9
    ERR_LICENSE_INVALID = -100
    ERR_LICENSE_EXPIRED = -101


class Backend(IntEnum):
    CPU_C99 = 0
    CPU_MT = 1
    CUDA = 2


class AccuracyMode(IntEnum):
    FAST = 0
    STRICT = 1


class Feature(IntFlag):
    TWO_LEVEL_HASH = 1 << 0
    HEAVY_TO_LIGHT = 1 << 1
    SPECTRAL_MOM = 1 << 2
    WARM_START = 1 << 3
    SMW_PINCH = 1 << 4
    UNIAXIAL_GUARD = 1 << 5
    DYNAMIC_CAP = 1 << 6
    ROLLING_RESIST = 1 << 7
    COHESION = 1 << 8
    FLUID_DRAG = 1 << 9
    FP64_AUDIT = 1 << 10
    DEFAULT = 0x00FF


class ShapeType(IntEnum):
    SPHERE = 0
    CAPSULE = 1
    CLUMP = 2


class BdryType(IntEnum):
    PLANE = 0
    CYLINDER = 1
    CAPSULE = 2
    OBB = 3


class Preset(IntEnum):
    HOPPER_POWDER = 0
    ROTATING_DRUM = 1
    EXCAVATOR_SOIL = 2
    ROVER_REGOLITH = 3
    ROBOT_GRIPPER = 4


class DemError(RuntimeError):
    """Raised when a CoreScalar DEM C ABI call returns a non-zero status code."""

    def __init__(self, status: int, message: str = "") -> None:
        self.status = int(status)
        super().__init__(f"CoreScalar DEM error ({self.status}): {message}")


# =========================================================================
# 2. Exact Binary-Layout ctypes Structures (Verified against C99 ABI)
# =========================================================================
class LicenseBlob(ctypes.Structure):
    _fields_ = [
        ("data", ctypes.POINTER(ctypes.c_uint8)),
        ("size", ctypes.c_size_t),
        ("device_id", ctypes.c_uint64),
    ]


class BodyDesc(ctypes.Structure):
    _fields_ = [
        ("shape_type", ctypes.c_uint32),
        ("material_id", ctypes.c_uint32),
        ("num_sub_spheres", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("mass_kg", ctypes.c_double),
        ("inertia_body", ctypes.c_double * 3),
        ("radius_m", ctypes.c_double),
        ("half_len_m", ctypes.c_double),
        ("c_lin", ctypes.c_double),
        ("c_ang", ctypes.c_double),
        ("sub_offset_b", (ctypes.c_double * 3) * MAX_CLUMP_SPHERES),
        ("sub_radius_m", ctypes.c_double * MAX_CLUMP_SPHERES),
    ]


class MatPair(ctypes.Structure):
    _fields_ = [
        ("mu_static", ctypes.c_double),
        ("mu_dynamic", ctypes.c_double),
        ("restitution", ctypes.c_double),
        ("mu_roll", ctypes.c_double),
        ("cohesion_e", ctypes.c_double),
        ("cohesion_range_m", ctypes.c_double),
    ]


class Boundary(ctypes.Structure):
    _fields_ = [
        ("bdry_type", ctypes.c_uint32),
        ("material_id", ctypes.c_uint32),
        ("inward_flag", ctypes.c_uint32),
        ("valid", ctypes.c_uint32),
        ("pos", ctypes.c_double * 3),
        ("quat", ctypes.c_double * 4),
        ("vel", ctypes.c_double * 3),
        ("omega", ctypes.c_double * 3),
        ("extents", ctypes.c_double * 3),
        ("age_ms", ctypes.c_uint32),
        ("max_age_ms", ctypes.c_uint32),
    ]


class BdryWrench(ctypes.Structure):
    _fields_ = [
        ("force_w", ctypes.c_double * 3),
        ("torque_w", ctypes.c_double * 3),
        ("min_clearance_m", ctypes.c_double),
        ("active_contacts", ctypes.c_uint32),
        ("clamped_contacts", ctypes.c_uint32),
    ]


class Vortex(ctypes.Structure):
    _fields_ = [
        ("center", ctypes.c_double * 3),
        ("j_vec", ctypes.c_double * 3),
        ("core_r_m", ctypes.c_double),
        ("vortex_spin_r_m", ctypes.c_double),
    ]


class FieldCfg(ctypes.Structure):
    _fields_ = [
        ("gravity_w", ctypes.c_double * 3),
        ("bg_flow_mps", ctypes.c_double * 3),
        ("fluid_drag_gain", ctypes.c_double),
        ("vorticity_spin_gain", ctypes.c_double),
        ("lambda_bar", ctypes.c_double),
        ("delta_lambda", ctypes.c_double),
        ("principal_u", ctypes.c_double * 3),
        ("asym_cross_vec", ctypes.c_double * 3),
        ("num_vortices", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32),
        ("vortices", Vortex * MAX_VORTICES),
    ]


class Config(ctypes.Structure):
    _fields_ = [
        ("abi_version", ctypes.c_uint32),
        ("backend", ctypes.c_uint32),
        ("accuracy_mode", ctypes.c_uint32),
        ("feature_flags", ctypes.c_uint32),
        ("max_bodies", ctypes.c_uint32),
        ("max_boundaries", ctypes.c_uint32),
        ("max_pairs", ctypes.c_uint32),
        ("num_threads", ctypes.c_uint32),
        ("d_hat_m", ctypes.c_double),
        ("e_crit", ctypes.c_double),
        ("d_clamp_m", ctypes.c_double),
        ("eps_u_target_m", ctypes.c_double),
        ("u_stribeck_m", ctypes.c_double),
        ("margin_frame_m", ctypes.c_double),
        ("eta_fp", ctypes.c_double),
        ("eta_ccd", ctypes.c_double),
        ("refract_gamma0", ctypes.c_double),
        ("momentum_max", ctypes.c_double),
        ("warm_start_gain", ctypes.c_double),
        ("tol_grad_n", ctypes.c_double),
        ("tol_dx_m", ctypes.c_double),
        ("cont_sweeps", ctypes.c_uint32),
        ("max_sweeps", ctypes.c_uint32),
    ]


class StateView(ctypes.Structure):
    _fields_ = [
        ("pos", ctypes.POINTER(ctypes.c_double)),
        ("quat", ctypes.POINTER(ctypes.c_double)),
        ("vel", ctypes.POINTER(ctypes.c_double)),
        ("omega", ctypes.POINTER(ctypes.c_double)),
        ("f_ext_opt", ctypes.POINTER(ctypes.c_double)),
        ("t_ext_opt", ctypes.POINTER(ctypes.c_double)),
    ]


class StepStats(ctypes.Structure):
    _fields_ = [
        ("total_sweeps", ctypes.c_uint32),
        ("cap_hits", ctypes.c_uint32),
        ("bp_rebuilds", ctypes.c_uint32),
        ("sub_csr_rebuilds", ctypes.c_uint32),
        ("fast_path_hits", ctypes.c_uint32),
        ("ccd_clamps", ctypes.c_uint32),
        ("smw_pinch_fixes", ctypes.c_uint32),
        ("active_pairs", ctypes.c_uint32),
        ("worst_dq_m", ctypes.c_double),
        ("worst_grad_n", ctypes.c_double),
        ("min_clearance_m", ctypes.c_double),
        ("kinetic_energy_j", ctypes.c_double),
    ]


class Diag(ctypes.Structure):
    _fields_ = [
        ("workspace_bytes_used", ctypes.c_size_t),
        ("heap_alloc_bytes", ctypes.c_uint64),
        ("total_frames", ctypes.c_uint64),
        ("total_substeps", ctypes.c_uint64),
        ("active_backend", ctypes.c_uint32),
        ("num_bodies_loaded", ctypes.c_uint32),
        ("num_boundaries_loaded", ctypes.c_uint32),
        ("two_level_hash_active", ctypes.c_uint32),
        ("mass_ratio", ctypes.c_double),
        ("radius_ratio", ctypes.c_double),
    ]


# =========================================================================
# 3. 64-Byte Aligned Static Arena & SoA State Buffers
# =========================================================================
class AlignedArena:
    """Caller-owned 64-byte aligned workspace buffer passed into cs_dem_init."""

    def __init__(self, size_bytes: int) -> None:
        if size_bytes <= 0:
            raise ValueError("Arena size must be positive.")
        self.size = int(size_bytes)
        self._backing = (ctypes.c_uint8 * (self.size + WORKSPACE_ALIGN))()
        base_addr = ctypes.addressof(self._backing)
        offset = (WORKSPACE_ALIGN - (base_addr % WORKSPACE_ALIGN)) % WORKSPACE_ALIGN
        self._offset = offset
        self.addr = base_addr + offset
        self.ptr = ctypes.c_void_p(self.addr)

    def scrub(self, byte_value: int) -> None:
        ctypes.memset(self.ptr, int(byte_value) & 0xFF, self.size)


class DemState:
    """Structure-of-Arrays (SoA) particle state buffer with optional NumPy zero-copy views."""

    def __init__(self, num_bodies: int) -> None:
        if num_bodies < 0:
            raise ValueError("num_bodies must be >= 0.")
        self.num_bodies = int(num_bodies)
        self.pos = (ctypes.c_double * (self.num_bodies * 3))()
        self.quat = (ctypes.c_double * (self.num_bodies * 4))()
        self.vel = (ctypes.c_double * (self.num_bodies * 3))()
        self.omega = (ctypes.c_double * (self.num_bodies * 3))()
        self.f_ext: Optional[ctypes.Array] = None
        self.t_ext: Optional[ctypes.Array] = None
        self.clear_identity()

    def clear_identity(self) -> None:
        ctypes.memset(self.pos, 0, ctypes.sizeof(self.pos))
        ctypes.memset(self.quat, 0, ctypes.sizeof(self.quat))
        ctypes.memset(self.vel, 0, ctypes.sizeof(self.vel))
        ctypes.memset(self.omega, 0, ctypes.sizeof(self.omega))
        for i in range(self.num_bodies):
            self.quat[i * 4] = 1.0

    def enable_external_wrench(self) -> None:
        self.f_ext = (ctypes.c_double * (self.num_bodies * 3))()
        self.t_ext = (ctypes.c_double * (self.num_bodies * 3))()

    def view(self) -> StateView:
        v = StateView()
        v.pos = ctypes.cast(self.pos, ctypes.POINTER(ctypes.c_double))
        v.quat = ctypes.cast(self.quat, ctypes.POINTER(ctypes.c_double))
        v.vel = ctypes.cast(self.vel, ctypes.POINTER(ctypes.c_double))
        v.omega = ctypes.cast(self.omega, ctypes.POINTER(ctypes.c_double))
        if self.f_ext is not None:
            v.f_ext_opt = ctypes.cast(self.f_ext, ctypes.POINTER(ctypes.c_double))
        if self.t_ext is not None:
            v.t_ext_opt = ctypes.cast(self.t_ext, ctypes.POINTER(ctypes.c_double))
        return v

    def as_numpy(self) -> Tuple[object, object, object, object]:
        """Return zero-copy (pos[N,3], quat[N,4], vel[N,3], omega[N,3]) NumPy views."""
        if _np is None:
            raise ImportError("NumPy is not installed; use ctypes arrays pos/quat/vel/omega directly.")
        n = self.num_bodies
        return (
            _np.ctypeslib.as_array(self.pos).reshape(n, 3),
            _np.ctypeslib.as_array(self.quat).reshape(n, 4),
            _np.ctypeslib.as_array(self.vel).reshape(n, 3),
            _np.ctypeslib.as_array(self.omega).reshape(n, 3),
        )

    def to_bytes(self) -> bytes:
        return (
            bytes(self.pos)
            + bytes(self.quat)
            + bytes(self.vel)
            + bytes(self.omega)
        )


# =========================================================================
# 4. Appendix A Presets & Co-Simulation Bridge (exact C header parity)
# =========================================================================
def recommended_max_age_ms(preset: Preset) -> int:
    table = {
        Preset.HOPPER_POWDER: 0,
        Preset.ROTATING_DRUM: 50,
        Preset.EXCAVATOR_SOIL: 50,
        Preset.ROVER_REGOLITH: 100,
        Preset.ROBOT_GRIPPER: 20,
    }
    return table.get(Preset(preset), 50)


def apply_preset(
    preset: Preset,
    lite: bool = False,
) -> Tuple[Config, MatPair, FieldCfg]:
    p = Preset(preset)
    d_hat_map = {
        Preset.HOPPER_POWDER: 5.0e-4,
        Preset.ROTATING_DRUM: 1.0e-3,
        Preset.EXCAVATOR_SOIL: 3.0e-3,
        Preset.ROVER_REGOLITH: 1.5e-3,
        Preset.ROBOT_GRIPPER: 5.0e-4,
    }
    d_hat = d_hat_map[p]
    cfg = Config()
    cfg.abi_version = ABI_VERSION
    cfg.backend = int(Backend.CPU_C99)
    cfg.feature_flags = int(Feature.DEFAULT)
    cfg.max_bodies = 512 if lite else 8192
    cfg.max_boundaries = 32 if lite else 128
    cfg.max_pairs = 16384 if lite else 262144
    cfg.num_threads = 0
    cfg.d_hat_m = d_hat
    cfg.d_clamp_m = 1.0e-9
    cfg.eps_u_target_m = 1.0e-4
    cfg.u_stribeck_m = 2.0e-3
    cfg.eta_fp = 0.80
    cfg.eta_ccd = 0.85
    cfg.cont_sweeps = 8

    mat = MatPair()
    field = FieldCfg()
    field.gravity_w[:] = (0.0, 0.0, -1.622 if p == Preset.ROVER_REGOLITH else -9.80665)
    field.lambda_bar = 1.0
    field.principal_u[:] = (0.0, 0.0, 1.0)

    if p == Preset.HOPPER_POWDER:
        cfg.accuracy_mode = int(AccuracyMode.STRICT)
        cfg.e_crit = 0.08
        cfg.margin_frame_m = 6.0e-3
        cfg.refract_gamma0 = 0.20
        cfg.momentum_max = 0.65
        cfg.warm_start_gain = 0.40
        cfg.tol_grad_n = 1.0e-3
        cfg.tol_dx_m = 5.0e-6
        cfg.max_sweeps = 120
        mat.mu_static, mat.mu_dynamic, mat.restitution, mat.mu_roll = 0.45, 0.35, 0.20, 0.12
        mat.cohesion_e, mat.cohesion_range_m = 0.0, 2.0 * d_hat
    elif p == Preset.ROTATING_DRUM:
        cfg.accuracy_mode = int(AccuracyMode.FAST)
        cfg.e_crit = 0.10
        cfg.margin_frame_m = 1.5e-2
        cfg.refract_gamma0 = 0.25
        cfg.momentum_max = 0.70
        cfg.warm_start_gain = 0.35
        cfg.tol_grad_n = 5.0e-3
        cfg.tol_dx_m = 1.0e-5
        cfg.max_sweeps = 100
        mat.mu_static, mat.mu_dynamic, mat.restitution, mat.mu_roll = 0.55, 0.45, 0.25, 0.15
        mat.cohesion_e, mat.cohesion_range_m = 0.0, 2.0 * d_hat
    elif p == Preset.EXCAVATOR_SOIL:
        cfg.accuracy_mode = int(AccuracyMode.FAST)
        cfg.feature_flags |= int(Feature.COHESION)
        cfg.e_crit = 0.15
        cfg.margin_frame_m = 4.0e-2
        cfg.refract_gamma0 = 0.30
        cfg.momentum_max = 0.60
        cfg.warm_start_gain = 0.40
        cfg.tol_grad_n = 1.0e-2
        cfg.tol_dx_m = 1.0e-5
        cfg.max_sweeps = 120
        mat.mu_static, mat.mu_dynamic, mat.restitution, mat.mu_roll = 0.70, 0.55, 0.10, 0.30
        mat.cohesion_e, mat.cohesion_range_m = 4.0, 2.5 * d_hat
    elif p == Preset.ROVER_REGOLITH:
        cfg.accuracy_mode = int(AccuracyMode.STRICT)
        cfg.feature_flags |= int(Feature.COHESION)
        cfg.e_crit = 0.05
        cfg.margin_frame_m = 2.0e-2
        cfg.refract_gamma0 = 0.25
        cfg.momentum_max = 0.60
        cfg.warm_start_gain = 0.35
        cfg.tol_grad_n = 2.0e-3
        cfg.tol_dx_m = 5.0e-6
        cfg.max_sweeps = 120
        mat.mu_static, mat.mu_dynamic, mat.restitution, mat.mu_roll = 0.75, 0.60, 0.10, 0.40
        mat.cohesion_e, mat.cohesion_range_m = 2.5, 2.0 * d_hat
    else:  # ROBOT_GRIPPER
        cfg.accuracy_mode = int(AccuracyMode.STRICT)
        cfg.e_crit = 0.12
        cfg.margin_frame_m = 1.0e-2
        cfg.refract_gamma0 = 0.20
        cfg.momentum_max = 0.55
        cfg.warm_start_gain = 0.30
        cfg.tol_grad_n = 1.0e-3
        cfg.tol_dx_m = 5.0e-6
        cfg.max_sweeps = 140
        mat.mu_static, mat.mu_dynamic, mat.restitution, mat.mu_roll = 0.80, 0.65, 0.15, 0.15
        mat.cohesion_e, mat.cohesion_range_m = 0.0, d_hat

    return cfg, mat, field


class CosimBridge:
    """Exact Python counterpart to header-only include/cs_dem_cosim_bridge.h."""

    @staticmethod
    def sanitize_quat(q_in: Optional[Sequence[float]]) -> Tuple[float, float, float, float]:
        if q_in is None:
            return (1.0, 0.0, 0.0, 0.0)
        w, x, y, z = float(q_in[0]), float(q_in[1]), float(q_in[2]), float(q_in[3])
        n2 = w * w + x * x + y * y + z * z
        if not (n2 > 1.0e-24) or not math.isfinite(n2):
            return (1.0, 0.0, 0.0, 0.0)
        inv_n = 1.0 / math.sqrt(n2)
        sgn = -1.0 if w < 0.0 else 1.0
        return (sgn * w * inv_n, sgn * x * inv_n, sgn * y * inv_n, sgn * z * inv_n)

    @staticmethod
    def apply_stale_guard(bdry: Boundary) -> bool:
        if bdry.valid == 0 or (bdry.max_age_ms > 0 and bdry.age_ms > bdry.max_age_ms):
            bdry.vel[:] = (0.0, 0.0, 0.0)
            bdry.omega[:] = (0.0, 0.0, 0.0)
            return True
        return False

    @classmethod
    def update_pose_wxyz(
        cls,
        bdry: Boundary,
        pos_w: Optional[Sequence[float]] = None,
        quat_wxyz: Optional[Sequence[float]] = None,
        vel_w: Optional[Sequence[float]] = None,
        omega_w: Optional[Sequence[float]] = None,
        age_ms: int = 0,
        valid: int = 1,
    ) -> bool:
        bdry.valid = int(valid)
        bdry.age_ms = int(age_ms)
        if pos_w is not None:
            bdry.pos[:] = (float(pos_w[0]), float(pos_w[1]), float(pos_w[2]))
        if quat_wxyz is not None:
            bdry.quat[:] = cls.sanitize_quat(quat_wxyz)
        if vel_w is not None:
            bdry.vel[:] = (float(vel_w[0]), float(vel_w[1]), float(vel_w[2]))
        if omega_w is not None:
            bdry.omega[:] = (float(omega_w[0]), float(omega_w[1]), float(omega_w[2]))
        return cls.apply_stale_guard(bdry)

    @classmethod
    def from_ros2_pose(
        cls,
        bdry: Boundary,
        pos_xyz: Optional[Sequence[float]],
        quat_xyzw: Optional[Sequence[float]],
        twist_lin: Optional[Sequence[float]],
        twist_ang: Optional[Sequence[float]],
        age_ms: int = 0,
        valid: int = 1,
    ) -> bool:
        q_wxyz = None
        if quat_xyzw is not None:
            q_wxyz = (quat_xyzw[3], quat_xyzw[0], quat_xyzw[1], quat_xyzw[2])
        return cls.update_pose_wxyz(bdry, pos_xyz, q_wxyz, twist_lin, twist_ang, age_ms, valid)

    @classmethod
    def from_unity_pose(
        cls,
        bdry: Boundary,
        pos_u: Optional[Sequence[float]],
        quat_u_xyzw: Optional[Sequence[float]],
        vel_u: Optional[Sequence[float]],
        omega_u: Optional[Sequence[float]],
        age_ms: int = 0,
        valid: int = 1,
    ) -> bool:
        p_w = (pos_u[0], pos_u[2], pos_u[1]) if pos_u is not None else None
        q_w = (quat_u_xyzw[3], -quat_u_xyzw[0], -quat_u_xyzw[2], -quat_u_xyzw[1]) if quat_u_xyzw is not None else None
        v_w = (vel_u[0], vel_u[2], vel_u[1]) if vel_u is not None else None
        w_w = (-omega_u[0], -omega_u[2], -omega_u[1]) if omega_u is not None else None
        return cls.update_pose_wxyz(bdry, p_w, q_w, v_w, w_w, age_ms, valid)

    @classmethod
    def from_eskf_ned(
        cls,
        bdry: Boundary,
        pos_ned: Optional[Sequence[float]],
        quat_b2ned_wxyz: Optional[Sequence[float]],
        vel_ned: Optional[Sequence[float]],
        omega_ned: Optional[Sequence[float]],
        age_ms: int = 0,
        valid: int = 1,
    ) -> bool:
        p_enu = (pos_ned[1], pos_ned[0], -pos_ned[2]) if pos_ned is not None else None
        q_enu = None
        if quat_b2ned_wxyz is not None:
            s = 0.70710678118654752440
            bw, bx, by, bz = quat_b2ned_wxyz[0], quat_b2ned_wxyz[1], quat_b2ned_wxyz[2], quat_b2ned_wxyz[3]
            q_enu = (-s * (bx + by), s * (bw + bz), s * (bw - bz), s * (by - bx))
        v_enu = (vel_ned[1], vel_ned[0], -vel_ned[2]) if vel_ned is not None else None
        w_enu = (omega_ned[1], omega_ned[0], -omega_ned[2]) if omega_ned is not None else None
        return cls.update_pose_wxyz(bdry, p_enu, q_enu, v_enu, w_enu, age_ms, valid)

    @classmethod
    def wrench_world_to_body(
        cls,
        bdry: Boundary,
        wrench_w: BdryWrench,
    ) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
        w, x, y, z = cls.sanitize_quat(bdry.quat)
        r00 = 1.0 - 2.0 * (y * y + z * z)
        r01 = 2.0 * (x * y - w * z)
        r02 = 2.0 * (x * z + w * y)
        r10 = 2.0 * (x * y + w * z)
        r11 = 1.0 - 2.0 * (x * x + z * z)
        r12 = 2.0 * (y * z - w * x)
        r20 = 2.0 * (x * z - w * y)
        r21 = 2.0 * (y * z + w * x)
        r22 = 1.0 - 2.0 * (x * x + y * y)
        fx, fy, fz = wrench_w.force_w[0], wrench_w.force_w[1], wrench_w.force_w[2]
        tx, ty, tz = wrench_w.torque_w[0], wrench_w.torque_w[1], wrench_w.torque_w[2]
        fb = (
            r00 * fx + r10 * fy + r20 * fz,
            r01 * fx + r11 * fy + r21 * fz,
            r02 * fx + r12 * fy + r22 * fz,
        )
        tb = (
            r00 * tx + r10 * ty + r20 * tz,
            r01 * tx + r11 * ty + r21 * tz,
            r02 * tx + r12 * ty + r22 * tz,
        )
        return fb, tb

    @staticmethod
    def wrench_world_to_unity(
        wrench_w: BdryWrench,
    ) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
        fu = (wrench_w.force_w[0], wrench_w.force_w[2], wrench_w.force_w[1])
        tu = (-wrench_w.torque_w[0], -wrench_w.torque_w[2], -wrench_w.torque_w[1])
        return fu, tu


# =========================================================================
# 5. Shared Library Loader & 15-Symbol ABI Binder
# =========================================================================
def _bind_abi(lib: ctypes.CDLL) -> ctypes.CDLL:
    c_void_p = ctypes.c_void_p
    c_int = ctypes.c_int
    c_u32 = ctypes.c_uint32
    c_dbl = ctypes.c_double
    c_sz = ctypes.c_size_t
    P = ctypes.POINTER

    # 1..5: Version, Defaults & Sizing
    lib.cs_dem_get_abi_version.argtypes = []
    lib.cs_dem_get_abi_version.restype = c_u32

    lib.cs_dem_default_config.argtypes = [c_int, P(Config)]
    lib.cs_dem_default_config.restype = c_int

    lib.cs_dem_default_field.argtypes = [P(FieldCfg)]
    lib.cs_dem_default_field.restype = None

    lib.cs_dem_default_mat_pair.argtypes = [P(MatPair)]
    lib.cs_dem_default_mat_pair.restype = None

    lib.cs_dem_workspace_size.argtypes = [P(Config)]
    lib.cs_dem_workspace_size.restype = c_sz

    # 6..7: Lifecycle
    lib.cs_dem_init.argtypes = [c_void_p, c_sz, P(Config), P(LicenseBlob), P(c_void_p)]
    lib.cs_dem_init.restype = c_int

    lib.cs_dem_reset.argtypes = [c_void_p]
    lib.cs_dem_reset.restype = c_int

    # 8..11: Scene & Physics Setters
    lib.cs_dem_set_bodies.argtypes = [c_void_p, P(BodyDesc), c_u32]
    lib.cs_dem_set_bodies.restype = c_int

    lib.cs_dem_set_material_pair.argtypes = [c_void_p, c_u32, c_u32, P(MatPair)]
    lib.cs_dem_set_material_pair.restype = c_int

    lib.cs_dem_set_field.argtypes = [c_void_p, P(FieldCfg)]
    lib.cs_dem_set_field.restype = c_int

    lib.cs_dem_set_boundaries.argtypes = [c_void_p, P(Boundary), c_u32]
    lib.cs_dem_set_boundaries.restype = c_int

    # 12..15: Stepping, Audit & Diagnostics
    lib.cs_dem_step_frame.argtypes = [c_void_p, P(StateView), c_dbl, c_u32, P(BdryWrench), P(StepStats)]
    lib.cs_dem_step_frame.restype = c_int

    lib.cs_dem_audit_clearance.argtypes = [c_void_p, P(StateView), P(c_dbl), P(c_dbl)]
    lib.cs_dem_audit_clearance.restype = c_int

    lib.cs_dem_get_diagnostics.argtypes = [c_void_p, P(Diag)]
    lib.cs_dem_get_diagnostics.restype = c_int

    lib.cs_dem_status_string.argtypes = [c_int]
    lib.cs_dem_status_string.restype = ctypes.c_char_p
    return lib


def load_library(
    path: Optional[Union[str, os.PathLike]] = None,
    variant: str = "cpu",
) -> ctypes.CDLL:
    """Load and bind a CoreScalar DEM shared library (.so / .dylib / .dll)."""
    if path is not None:
        return _bind_abi(ctypes.CDLL(str(path)))

    ext = ".dll" if sys.platform.startswith("win") else (".dylib" if sys.platform == "darwin" else ".so")
    prefix = "" if sys.platform.startswith("win") else "lib"
    stem = f"{prefix}cs_dem_{variant}{ext}"
    pkg_root = Path(__file__).resolve().parents[2]
    candidates = [
        pkg_root / "build" / stem,
        pkg_root / "lib" / stem,
        Path.cwd() / "build" / stem,
        Path(stem),
    ]
    for cand in candidates:
        if cand.exists():
            return _bind_abi(ctypes.CDLL(str(cand)))
    return _bind_abi(ctypes.CDLL(stem))


# =========================================================================
# 6. High-Level DemEngine Context Manager
# =========================================================================
class DemEngine:
    """High-level Python interface to CoreScalar DEM Engine (0-Heap C99 Core)."""

    def __init__(
        self,
        cfg: Optional[Config] = None,
        lib_path: Optional[Union[str, os.PathLike]] = None,
        variant: str = "cpu",
        license_blob: Optional[LicenseBlob] = None,
        scrub_byte: Optional[int] = None,
    ) -> None:
        self._lib = load_library(lib_path, variant=variant)
        self._ctx = ctypes.c_void_p(0)
        self._arena: Optional[AlignedArena] = None
        self._num_boundaries = 0

        if cfg is None:
            cfg = self.default_config(AccuracyMode.FAST)
        self.cfg = cfg

        req = self.workspace_size(cfg)
        if req == 0:
            raise DemError(Status.ERR_INVALID_ARG, "cs_dem_workspace_size returned 0 for config.")
        self._arena = AlignedArena(req)
        if scrub_byte is not None:
            self._arena.scrub(scrub_byte)

        lic_ptr = ctypes.byref(license_blob) if license_blob is not None else None
        st = self._lib.cs_dem_init(
            self._arena.ptr,
            self._arena.size,
            ctypes.byref(cfg),
            lic_ptr,
            ctypes.byref(self._ctx),
        )
        self._check(st)

    def __enter__(self) -> "DemEngine":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def close(self) -> None:
        self._ctx = ctypes.c_void_p(0)
        self._arena = None

    def _check(self, st: int) -> None:
        if st != Status.OK:
            msg_b = self._lib.cs_dem_status_string(int(st))
            msg = msg_b.decode("utf-8", errors="replace") if msg_b else "UNKNOWN"
            raise DemError(st, msg)

    @property
    def abi_version(self) -> int:
        return int(self._lib.cs_dem_get_abi_version())

    def status_string(self, status: int) -> str:
        raw = self._lib.cs_dem_status_string(int(status))
        return raw.decode("utf-8", errors="replace") if raw else ""

    def default_config(self, mode: AccuracyMode = AccuracyMode.FAST) -> Config:
        cfg = Config()
        self._check(self._lib.cs_dem_default_config(int(mode), ctypes.byref(cfg)))
        return cfg

    def default_field(self) -> FieldCfg:
        fld = FieldCfg()
        self._lib.cs_dem_default_field(ctypes.byref(fld))
        return fld

    def default_mat_pair(self) -> MatPair:
        mp = MatPair()
        self._lib.cs_dem_default_mat_pair(ctypes.byref(mp))
        return mp

    def workspace_size(self, cfg: Config) -> int:
        return int(self._lib.cs_dem_workspace_size(ctypes.byref(cfg)))

    def reset(self) -> None:
        self._check(self._lib.cs_dem_reset(self._ctx))

    def set_bodies(self, bodies: Sequence[BodyDesc]) -> None:
        n = len(bodies)
        arr = (BodyDesc * n)(*bodies) if n > 0 else None
        self._check(self._lib.cs_dem_set_bodies(self._ctx, arr, n))

    def set_material_pair(self, mat_a: int, mat_b: int, pair: MatPair) -> None:
        self._check(self._lib.cs_dem_set_material_pair(self._ctx, int(mat_a), int(mat_b), ctypes.byref(pair)))

    def set_field(self, field: FieldCfg) -> None:
        self._check(self._lib.cs_dem_set_field(self._ctx, ctypes.byref(field)))

    def set_boundaries(self, boundaries: Sequence[Boundary]) -> None:
        b = len(boundaries)
        arr = (Boundary * b)(*boundaries) if b > 0 else None
        self._check(self._lib.cs_dem_set_boundaries(self._ctx, arr, b))
        self._num_boundaries = b

    def step_frame(
        self,
        state: Union[DemState, StateView],
        dt_frame_s: float,
        substeps: int,
        want_wrenches: bool = True,
    ) -> Tuple[Optional[ctypes.Array], StepStats]:
        view = state.view() if isinstance(state, DemState) else state
        wrenches = (BdryWrench * self._num_boundaries)() if (want_wrenches and self._num_boundaries > 0) else None
        stats = StepStats()
        self._check(
            self._lib.cs_dem_step_frame(
                self._ctx,
                ctypes.byref(view),
                float(dt_frame_s),
                int(substeps),
                wrenches,
                ctypes.byref(stats),
            )
        )
        return wrenches, stats

    def audit_clearance(self, state: Union[DemState, StateView]) -> Tuple[float, float]:
        view = state.view() if isinstance(state, DemState) else state
        g_body = ctypes.c_double(0.0)
        g_bdry = ctypes.c_double(0.0)
        self._check(
            self._lib.cs_dem_audit_clearance(
                self._ctx,
                ctypes.byref(view),
                ctypes.byref(g_body),
                ctypes.byref(g_bdry),
            )
        )
        return float(g_body.value), float(g_bdry.value)

    def diagnostics(self) -> Diag:
        diag = Diag()
        self._check(self._lib.cs_dem_get_diagnostics(self._ctx, ctypes.byref(diag)))
        return diag


def make_sphere(
    mass_kg: float,
    radius_m: float,
    material_id: int = 0,
    c_lin: float = 0.02,
    c_ang: float = 1.0e-5,
) -> BodyDesc:
    b = BodyDesc()
    j = 0.4 * mass_kg * radius_m * radius_m
    b.shape_type = int(ShapeType.SPHERE)
    b.material_id = int(material_id)
    b.num_sub_spheres = 1
    b.mass_kg = float(mass_kg)
    b.inertia_body[:] = (j, j, j)
    b.radius_m = float(radius_m)
    b.c_lin = float(c_lin)
    b.c_ang = float(c_ang)
    return b


def make_capsule(
    mass_kg: float,
    radius_m: float,
    half_len_m: float,
    j_xy: float,
    j_z: float,
    material_id: int = 0,
    c_lin: float = 0.02,
    c_ang: float = 1.0e-5,
) -> BodyDesc:
    b = BodyDesc()
    b.shape_type = int(ShapeType.CAPSULE)
    b.material_id = int(material_id)
    b.num_sub_spheres = 1
    b.mass_kg = float(mass_kg)
    b.inertia_body[:] = (float(j_xy), float(j_xy), float(j_z))
    b.radius_m = float(radius_m)
    b.half_len_m = float(half_len_m)
    b.c_lin = float(c_lin)
    b.c_ang = float(c_ang)
    return b


def make_clump2(
    mass_kg: float,
    half_sep_x: float,
    sub_radius_m: float,
    j_x: float,
    j_yz: float,
    material_id: int = 0,
    c_lin: float = 0.02,
    c_ang: float = 1.0e-5,
) -> BodyDesc:
    b = BodyDesc()
    b.shape_type = int(ShapeType.CLUMP)
    b.material_id = int(material_id)
    b.num_sub_spheres = 2
    b.mass_kg = float(mass_kg)
    b.inertia_body[:] = (float(j_x), float(j_yz), float(j_yz))
    b.sub_offset_b[0][:] = (-float(half_sep_x), 0.0, 0.0)
    b.sub_radius_m[0] = float(sub_radius_m)
    b.sub_offset_b[1][:] = (float(half_sep_x), 0.0, 0.0)
    b.sub_radius_m[1] = float(sub_radius_m)
    b.c_lin = float(c_lin)
    b.c_ang = float(c_ang)
    return b


def make_plane(
    pos: Sequence[float] = (0.0, 0.0, 0.0),
    quat_wxyz: Sequence[float] = (1.0, 0.0, 0.0, 0.0),
    material_id: int = 0,
) -> Boundary:
    bd = Boundary()
    bd.bdry_type = int(BdryType.PLANE)
    bd.material_id = int(material_id)
    bd.valid = 1
    bd.pos[:] = (float(pos[0]), float(pos[1]), float(pos[2]))
    bd.quat[:] = (float(quat_wxyz[0]), float(quat_wxyz[1]), float(quat_wxyz[2]), float(quat_wxyz[3]))
    return bd


__all__ = [
    "ABI_MAJOR", "ABI_MINOR", "ABI_PATCH", "ABI_VERSION",
    "WORKSPACE_ALIGN", "CTX_MAGIC", "MAX_CLUMP_SPHERES", "MAX_MATERIALS", "MAX_VORTICES",
    "Status", "Backend", "AccuracyMode", "Feature", "ShapeType", "BdryType", "Preset",
    "DemError", "LicenseBlob", "BodyDesc", "MatPair", "Boundary", "BdryWrench",
    "Vortex", "FieldCfg", "Config", "StateView", "StepStats", "Diag",
    "AlignedArena", "DemState", "CosimBridge", "DemEngine",
    "apply_preset", "recommended_max_age_ms", "load_library",
    "make_sphere", "make_capsule", "make_clump2", "make_plane",
]
