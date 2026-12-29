"""6-DOF terrain-aware asymmetric rover model (``RigidBodyNLRover``) and derived ``RoverROM``."""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field, fields
from pathlib import Path
from typing import Any, Self

import numpy as np
from scipy.integrate import solve_ivp
from scipy.linalg import expm
from scipy.optimize import least_squares

from evader_py.estimation.description import DEFAULT_ROVER_MODEL, model_param_path
from evader_py.json_params import JsonParams, _tuples
from evader_py.terrain import (
    FlatTerrainSurface,
    TerrainSurface,
    evaluate_pacejka_forces,
)

G = 9.80665
NW = 4  # wheel order: [fl, fr, rr, rl]
MAX_TAN_STEER_RAD = 1.2  # < pi/2 mechanical bound to prevent tan(steer) pole in ODE
STEER_BLEND_SPEED_MPS = 0.1  # smooth transition width around v = 0 for forward/reverse steer gain
STEER_BLEND_STICK = 0.05  # smooth transition width around u = 0 for left/right steer gain
DRIVE_BLEND_STICK = 0.05  # smooth transition width around u = 0 for forward/reverse drive params

# ---------------------------------------------------------------------------
# State Indices: Derived Reduced-Order Model (RoverROM, NX = 9)
# [px, py, pz, roll, pitch, yaw, v, steer_rad, u_v_lag]
# ---------------------------------------------------------------------------
IX, IY, IZ, IROLL, IPITCH, IYAW, IV, ISTEER, IV_LAG = range(9)
NX = 9
NU = 2  # [steer_stick, throttle_stick] in [-1, 1]

# ---------------------------------------------------------------------------
# State Slices: Full 35-State RigidBodyNLRover (NX_NL = 35, NDX_NL = 34)
# [p(3), q(4), v(3), omega(3), omega_w(4), kappa_hat(4), alpha_hat(4),
#  delta_s(4), delta_s_dot(4), delta(1), u(1)]
# ---------------------------------------------------------------------------
IP = slice(0, 3)
IQ = slice(3, 7)  # scalar-first quaternion [qw, qx, qy, qz]
IV_B = slice(7, 10)
IOMEGA_B = slice(10, 13)
IOMEGA_W = slice(13, 17)
IKAPPA = slice(17, 21)
IALPHA = slice(21, 25)
IDELTA_S = slice(25, 29)
IDELTA_S_DOT = slice(29, 33)
IDELTA_NL = 33
IU_NL = 34
NX_NL = 35
NDX_NL = 34  # tangent error-state dimension (3 for attitude error in so(3))

# Tangent error-state slices for delta_x in R^34
EDP = slice(0, 3)
EDTHETA = slice(3, 6)
EDV = slice(6, 9)
EDOMEGA = slice(9, 12)
EDREST = slice(12, 34)

_RAW_DEFAULTS = json.loads(model_param_path(DEFAULT_ROVER_MODEL).read_text(encoding="utf-8"))


# ---------------------------------------------------------------------------
# Math, SO(3), and Smooth Nonlinearity Helpers
# ---------------------------------------------------------------------------


def wrap_pi(angle: float | np.ndarray) -> float | np.ndarray:
    """Wrap angle(s) to [-pi, pi)."""
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def smooth_deadzone(u: float, deadzone: float) -> tuple[float, float]:
    """Smooth C-infinity stick deadzone mapping [-1, 1] -> [-1, 1] with exact derivative."""
    if deadzone <= 0.0:
        return u, 1.0
    d = min(deadzone, 0.9)
    inv_norm = 1.0 / (1.0 - d * math.tanh(1.0 / d))
    th = math.tanh(u / d)
    return (u - d * th) * inv_norm, (th * th) * inv_norm


def smooth_saturate(raw: float, limit: float) -> tuple[float, float]:
    """Smooth symmetric saturation ``limit * tanh(raw / limit)`` with exact derivative."""
    if limit <= 0.0:
        return raw, 1.0
    th = math.tanh(raw / limit)
    return limit * th, 1.0 - th * th


def smooth_saturate_asym(raw: float, limit_neg: float, limit_pos: float) -> tuple[float, float]:
    """Smooth asymmetric saturation with ``limit_neg >= 0`` (for raw < 0) and ``limit_pos >= 0``."""
    if limit_neg <= 0.0 and limit_pos <= 0.0:
        return raw, 1.0
    if limit_neg == limit_pos:
        return smooth_saturate(raw, limit_pos)
    alpha = 0.5 * (1.0 + math.tanh(raw / max(0.05 * max(limit_neg, limit_pos), 1e-3)))
    lim = limit_neg + alpha * (limit_pos - limit_neg)
    return smooth_saturate(raw, lim)


def smooth_steer_gain_quad(
    v: float,
    u: float,
    g_fl: float,
    g_fr: float,
    g_rl: float,
    g_rr: float,
) -> tuple[float, float, float]:
    """Smoothly blend 4-quadrant steer gains (fwd/rev x left/right); returns ``(g, dg/dv, dg/du)``."""
    if g_fl == g_fr == g_rl == g_rr:
        return g_fl, 0.0, 0.0
    th_v = math.tanh(v / STEER_BLEND_SPEED_MPS)
    th_u = math.tanh(u / STEER_BLEND_STICK)
    av = 0.5 * (1.0 + th_v)
    au = 0.5 * (1.0 + th_u)
    dav_dv = 0.5 * (1.0 - th_v * th_v) / STEER_BLEND_SPEED_MPS
    dau_du = 0.5 * (1.0 - th_u * th_u) / STEER_BLEND_STICK

    g_fwd = g_fr + au * (g_fl - g_fr)
    g_rev = g_rr + au * (g_rl - g_rr)
    g = g_rev + av * (g_fwd - g_rev)

    dg_dv = dav_dv * (g_fwd - g_rev)
    dg_du = dau_du * (av * (g_fl - g_fr) + (1.0 - av) * (g_rl - g_rr))
    return g, dg_dv, dg_du


def quat_normalize(q: np.ndarray) -> np.ndarray:
    """Normalize scalar-first quaternion ``[qw, qx, qy, qz]`` with canonical ``qw >= 0``."""
    q_arr = np.asarray(q, dtype=float)
    nrm = float(np.linalg.norm(q_arr))
    if nrm < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
    out = q_arr / nrm
    return -out if out[0] < 0.0 else out


def quat_multiply(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    """Hamilton product ``q1 (x) q2`` for scalar-first quaternions ``[w, x, y, z]``."""
    w1, x1, y1, z1 = float(q1[0]), float(q1[1]), float(q1[2]), float(q1[3])
    w2, x2, y2, z2 = float(q2[0]), float(q2[1]), float(q2[2]), float(q2[3])
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ],
        dtype=float,
    )


def quat_conj(q: np.ndarray) -> np.ndarray:
    """Quaternion conjugate ``[w, -x, -y, -z]``."""
    return np.array([q[0], -q[1], -q[2], -q[3]], dtype=float)


def quat_exp(dtheta: np.ndarray) -> np.ndarray:
    """Exponential map ``Exp(dtheta)`` from ``so(3)`` (rad) to unit quaternion ``[w, x, y, z]``."""
    th = float(np.linalg.norm(dtheta))
    if th < 1e-8:
        half = 0.5 * np.asarray(dtheta, dtype=float)
        return quat_normalize(np.array([1.0 - 0.125 * th * th, half[0], half[1], half[2]]))
    s = math.sin(0.5 * th) / th
    return np.array([math.cos(0.5 * th), s * dtheta[0], s * dtheta[1], s * dtheta[2]], dtype=float)


def quat_log(q: np.ndarray) -> np.ndarray:
    """Logarithmic map ``Log(q)`` from unit quaternion ``[w, x, y, z]`` to ``so(3)`` vector."""
    qn = quat_normalize(q)
    v = qn[1:4]
    nv = float(np.linalg.norm(v))
    if nv < 1e-10:
        return 2.0 * v
    return (2.0 * math.atan2(nv, float(qn[0])) / nv) * v


def quat_to_rotmat(q: np.ndarray) -> np.ndarray:
    """Convert scalar-first unit quaternion ``[qw, qx, qy, qz]`` to ``R_WB in SO(3)``."""
    w, x, y, z = quat_normalize(q)
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=float,
    )


def quat_from_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """ZYX intrinsic (extrinsic XYZ) Euler angles ``(roll, pitch, yaw)`` to ``[qw, qx, qy, qz]``."""
    hr, hp, hy = 0.5 * float(roll), 0.5 * float(pitch), 0.5 * float(yaw)
    cr, sr = math.cos(hr), math.sin(hr)
    cp, sp = math.cos(hp), math.sin(hp)
    cy, sy = math.cos(hy), math.sin(hy)
    return quat_normalize(
        np.array(
            [
                cr * cp * cy + sr * sp * sy,
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
            ],
            dtype=float,
        )
    )


def rpy_from_quat(q: np.ndarray) -> tuple[float, float, float]:
    """Extract ``(roll, pitch, yaw)`` (ZYX intrinsic / extrinsic XYZ) from ``[qw, qx, qy, qz]``."""
    R = quat_to_rotmat(q)
    roll = math.atan2(float(R[2, 1]), float(R[2, 2]))
    pitch = math.asin(max(-1.0, min(1.0, float(-R[2, 0]))))
    yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
    return roll, pitch, yaw


def rotmat_from_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Rotation matrix ``Rz(yaw) @ Ry(pitch) @ Rx(roll)``."""
    return quat_to_rotmat(quat_from_rpy(roll, pitch, yaw))


def quat_derivative(q: np.ndarray, omega_b: np.ndarray) -> np.ndarray:
    """Quaternion kinematics ``q_dot = 0.5 * q (x) [0, omega_b]``."""
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    wx, wy, wz = float(omega_b[0]), float(omega_b[1]), float(omega_b[2])
    return 0.5 * np.array(
        [
            -x * wx - y * wy - z * wz,
            w * wx + y * wz - z * wy,
            w * wy - x * wz + z * wx,
            w * wz + x * wy - y * wx,
        ],
        dtype=float,
    )


def rotz_batch(angles: np.ndarray) -> np.ndarray:
    """Batch z-axis rotation matrices ``R_z(angles)`` of shape ``(N, 3, 3)``."""
    c = np.cos(angles)
    s = np.sin(angles)
    R = np.zeros((angles.shape[0], 3, 3), dtype=float)
    R[:, 0, 0] = c
    R[:, 0, 1] = -s
    R[:, 1, 0] = s
    R[:, 1, 1] = c
    R[:, 2, 2] = 1.0
    return R


def softplus_and_sigmoid(z: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Numerically stable ``softplus(z) = log(1 + exp(z))`` and ``sigmoid(z)``."""
    sp = np.logaddexp(0.0, z)
    pos = z >= 0.0
    ez_neg = np.exp(-np.abs(z))
    sig = np.where(pos, 1.0 / (1.0 + ez_neg), ez_neg / (1.0 + ez_neg))
    return sp, sig


def skew3(v: np.ndarray) -> np.ndarray:
    """3x3 skew-symmetric cross-product matrix ``[v]_x``."""
    vx, vy, vz = float(v[0]), float(v[1]), float(v[2])
    return np.array([[0.0, -vz, vy], [vz, 0.0, -vx], [-vy, vx, 0.0]], dtype=float)


def boxplus_nl(x: np.ndarray, dx: np.ndarray) -> np.ndarray:
    """Manifold retraction ``x (+) dx`` for 35-state ``x`` and 34-DoF tangent ``dx``."""
    out = np.asarray(x, dtype=float).copy()
    out[IP] += dx[EDP]
    out[IQ] = quat_normalize(quat_multiply(quat_normalize(x[IQ]), quat_exp(dx[EDTHETA])))
    out[IV_B] += dx[EDV]
    out[IOMEGA_B] += dx[EDOMEGA]
    out[13:] += dx[EDREST]
    return out


def boxminus_nl(x_a: np.ndarray, x_b: np.ndarray) -> np.ndarray:
    """Manifold inverse ``x_a (-) x_b`` in R^34 such that ``boxplus_nl(x_b, dx) == x_a``."""
    dx = np.empty(NDX_NL, dtype=float)
    dx[EDP] = x_a[IP] - x_b[IP]
    q_rel = quat_multiply(quat_conj(quat_normalize(x_b[IQ])), quat_normalize(x_a[IQ]))
    dx[EDTHETA] = quat_log(q_rel)
    dx[EDV] = x_a[IV_B] - x_b[IV_B]
    dx[EDOMEGA] = x_a[IOMEGA_B] - x_b[IOMEGA_B]
    dx[EDREST] = x_a[13:] - x_b[13:]
    return dx


# ---------------------------------------------------------------------------
# Asymmetric Subsystem Parameter Dataclasses
# ---------------------------------------------------------------------------


def _as_tuple4(val: Any) -> tuple[float, float, float, float]:
    if isinstance(val, (int, float)):
        f = float(val)
        return (f, f, f, f)
    t = tuple(float(x) for x in val)
    if len(t) != 4:
        raise ValueError(f"expected scalar or 4-tuple for [fl, fr, rr, rl], got {val!r}")
    return t  # type: ignore[return-value]


@dataclass(frozen=True)
class ChassisParams(JsonParams):
    """Asymmetric 6-DOF rigid-body chassis mass, full inertia tensor, mounts, and beacon offset."""

    mass_kg: float = float(_RAW_DEFAULTS["chassis"]["mass_kg"])
    inertia_diag: tuple[float, float, float] = _tuples(_RAW_DEFAULTS["chassis"]["inertia_diag"])
    inertia_offdiag: tuple[float, float, float] = _tuples(
        _RAW_DEFAULTS["chassis"]["inertia_offdiag"]
    )  # (Ixy, Ixz, Iyz)
    l_f: float = float(_RAW_DEFAULTS["chassis"]["l_f"])
    l_r: float = float(_RAW_DEFAULTS["chassis"]["l_r"])
    # Per-wheel lateral and vertical strut mount positions in COG frame B for [fl, fr, rr, rl]
    y_mounts: tuple[float, float, float, float] = _tuples(_RAW_DEFAULTS["chassis"]["y_mounts"])
    h_mounts: tuple[float, float, float, float] = _tuples(_RAW_DEFAULTS["chassis"]["h_mounts"])
    # Per-wheel static suspension alignment angles (rad) for [fl, fr, rr, rl]
    toe_rad: tuple[float, float, float, float] = _tuples(_RAW_DEFAULTS["chassis"]["toe_rad"])
    camber_rad: tuple[float, float, float, float] = _tuples(_RAW_DEFAULTS["chassis"]["camber_rad"])
    caster_rad: tuple[float, float, float, float] = _tuples(_RAW_DEFAULTS["chassis"]["caster_rad"])
    # Lever-arm offset & orientation of base_link (beacon frame) in COG frame B
    p_beacon_b: tuple[float, float, float] = _tuples(_RAW_DEFAULTS["chassis"]["p_beacon_b"])
    rpy_beacon_b: tuple[float, float, float] = _tuples(_RAW_DEFAULTS["chassis"]["rpy_beacon_b"])
    beacon_height_m: float = float(_RAW_DEFAULTS["chassis"]["beacon_height_m"])
    drag_coeff: float = float(_RAW_DEFAULTS["chassis"]["drag_coeff"])
    gravity: float = float(_RAW_DEFAULTS["chassis"]["gravity"])

    @property
    def wheelbase(self) -> float:
        """Total longitudinal wheelbase ``l_f + l_r`` (m)."""
        return self.l_f + self.l_r

    @property
    def front_track(self) -> float:
        """Front axle track width ``y_fl - y_fr`` (m)."""
        return self.y_mounts[0] - self.y_mounts[1]

    @property
    def rear_track(self) -> float:
        """Rear axle track width ``y_rl - y_rr`` (m)."""
        return self.y_mounts[3] - self.y_mounts[2]

    @property
    def mean_track(self) -> float:
        """Mean track width across front and rear axles (m)."""
        return 0.5 * (self.front_track + self.rear_track)

    @property
    def inertia_matrix(self) -> np.ndarray:
        """Full symmetric 3x3 inertia tensor in COG frame B."""
        ixx, iyy, izz = self.inertia_diag
        ixy, ixz, iyz = self.inertia_offdiag
        return np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]], dtype=float)

    @property
    def inertia_inv(self) -> np.ndarray:
        """Inverse 3x3 inertia tensor."""
        return np.linalg.inv(self.inertia_matrix)

    @property
    def mount_offsets(self) -> np.ndarray:
        """Strut mount positions ``r_i`` in B, shape ``(4, 3)`` for ``[fl, fr, rr, rl]``."""
        return np.array(
            [
                [self.l_f, self.y_mounts[0], self.h_mounts[0]],
                [self.l_f, self.y_mounts[1], self.h_mounts[1]],
                [-self.l_r, self.y_mounts[2], self.h_mounts[2]],
                [-self.l_r, self.y_mounts[3], self.h_mounts[3]],
            ],
            dtype=float,
        )

    @property
    def mount_rotations(self) -> np.ndarray:
        """Strut-mount rotations ``R_BS_i`` of shape ``(4, 3, 3)`` from camber, caster, and toe."""
        if (
            all(v == 0.0 for v in self.toe_rad)
            and all(v == 0.0 for v in self.camber_rad)
            and all(v == 0.0 for v in self.caster_rad)
        ):
            return np.broadcast_to(np.eye(3, dtype=float), (NW, 3, 3)).copy()
        out = np.empty((NW, 3, 3), dtype=float)
        for i in range(NW):
            out[i] = rotmat_from_rpy(self.camber_rad[i], self.caster_rad[i], self.toe_rad[i])
        return out

    @property
    def beacon_rot_b(self) -> np.ndarray:
        """Rotation ``R_{B, beacon}`` from beacon frame (``base_link``) into COG frame B."""
        r, p, y = self.rpy_beacon_b
        if r == 0.0 and p == 0.0 and y == 0.0:
            return np.eye(3, dtype=float)
        return rotmat_from_rpy(r, p, y)

    def static_wheel_loads(self) -> np.ndarray:
        """Level static normal loads ``(4,)`` accounting for front/rear and left/right CG offsets."""
        mg = self.mass_kg * self.gravity
        L = max(self.wheelbase, 1e-6)
        f_front = mg * (self.l_r / L)
        f_rear = mg * (self.l_f / L)
        tf = max(self.front_track, 1e-6)
        tr = max(self.rear_track, 1e-6)
        # Moment balance sum(y_i * F_i) = 0 on each axle around COG y = 0:
        f_fl = f_front * (-self.y_mounts[1]) / tf
        f_fr = f_front * self.y_mounts[0] / tf
        f_rl = f_rear * (-self.y_mounts[2]) / tr
        f_rr = f_rear * self.y_mounts[3] / tr
        return np.maximum(np.array([f_fl, f_fr, f_rr, f_rl], dtype=float), 1e-3)


@dataclass(frozen=True)
class SuspensionParams(JsonParams):
    """Asymmetric 4-corner 2-DOF suspension parameters for ``[fl, fr, rr, rl]``."""

    k_s: tuple[float, float, float, float] = _tuples(_RAW_DEFAULTS["suspension"]["k_s"])
    c_s_compression: tuple[float, float, float, float] = _tuples(
        _RAW_DEFAULTS["suspension"]["c_s_compression"]
    )
    c_s_rebound: tuple[float, float, float, float] = _tuples(
        _RAW_DEFAULTS["suspension"]["c_s_rebound"]
    )
    delta_0: tuple[float, float, float, float] = _tuples(_RAW_DEFAULTS["suspension"]["delta_0"])
    m_u: tuple[float, float, float, float] = _tuples(_RAW_DEFAULTS["suspension"]["m_u"])

    def strut_force(self, delta_s: np.ndarray, delta_s_dot: np.ndarray) -> np.ndarray:
        """Compute 4-corner spring + smooth asymmetric bump/rebound damping strut force (N)."""
        ks = np.asarray(self.k_s, dtype=float)
        c_comp = np.asarray(self.c_s_compression, dtype=float)
        c_reb = np.asarray(self.c_s_rebound, dtype=float)
        gate = 0.5 * (1.0 + np.tanh(delta_s_dot / 0.02))
        c_eff = c_reb + gate * (c_comp - c_reb)
        return ks * delta_s + c_eff * delta_s_dot


@dataclass(frozen=True)
class TireContactParams(JsonParams):
    """Asymmetric 4-corner tire geometry, contact-patch quadrature, and slip relaxation."""

    radius_m: tuple[float, float, float, float] = _tuples(_RAW_DEFAULTS["tire"]["radius_m"])
    width_m: tuple[float, float, float, float] = _tuples(_RAW_DEFAULTS["tire"]["width_m"])
    wheel_inertia: tuple[float, float, float, float] = _tuples(
        _RAW_DEFAULTS["tire"]["wheel_inertia"]
    )
    sigma_l: tuple[float, float, float, float] = _tuples(_RAW_DEFAULTS["tire"]["sigma_l"])
    k_tire: tuple[float, float, float, float] = _tuples(_RAW_DEFAULTS["tire"]["k_tire"])
    c_kappa_scale: tuple[float, float, float, float] = _tuples(
        _RAW_DEFAULTS["tire"]["c_kappa_scale"]
    )
    c_alpha_scale: tuple[float, float, float, float] = _tuples(
        _RAW_DEFAULTS["tire"]["c_alpha_scale"]
    )
    v_eps: float = float(_RAW_DEFAULTS["tire"]["v_eps"])
    n_theta: int = int(_RAW_DEFAULTS["tire"]["n_theta"])
    n_y: int = int(_RAW_DEFAULTS["tire"]["n_y"])
    theta_max_rad: float = float(_RAW_DEFAULTS["tire"]["theta_max_rad"])
    eps_r: float = float(_RAW_DEFAULTS["tire"]["eps_r"])
    eps_c: float = float(_RAW_DEFAULTS["tire"]["eps_c"])

    @property
    def radii(self) -> np.ndarray:
        """Per-wheel unloaded radii ``(4,)``."""
        return np.asarray(self.radius_m, dtype=float)

    def sample_grid(self) -> tuple[np.ndarray, np.ndarray]:
        """Local tire-frame sample points ``(4, M, 3)`` and quadrature weights ``(4, M)``."""
        r0 = self.radii
        bw = np.asarray(self.width_m, dtype=float)
        thetas = (
            np.array([0.0])
            if self.n_theta == 1
            else np.linspace(-self.theta_max_rad, self.theta_max_rad, self.n_theta)
        )
        ys_norm = np.array([0.0]) if self.n_y == 1 else np.linspace(-0.5, 0.5, self.n_y)
        d_theta = (2.0 * self.theta_max_rad / self.n_theta) if self.n_theta > 1 else 1.0
        d_y_frac = (1.0 / self.n_y) if self.n_y > 1 else 1.0

        th_grid, yn_grid = np.meshgrid(thetas, ys_norm, indexing="ij")
        th_flat = th_grid.ravel()
        yn_flat = yn_grid.ravel()

        c_local = np.zeros((NW, th_flat.size, 3), dtype=float)
        c_local[:, :, 0] = r0[:, None] * np.sin(th_flat)[None, :]
        c_local[:, :, 1] = bw[:, None] * yn_flat[None, :]
        c_local[:, :, 2] = -r0[:, None] * np.cos(th_flat)[None, :]

        weights = np.broadcast_to(
            (r0 * d_theta * (bw * d_y_frac))[:, None], (NW, th_flat.size)
        ).copy()
        return c_local, weights


@dataclass(frozen=True)
class SteeringParams(JsonParams):
    """4-quadrant asymmetric steering actuator parameters (fwd/rev x left/right)."""

    max_steer_rad: float = float(_RAW_DEFAULTS["steering"]["max_steer_rad"])
    gain_fwd_left: float = float(_RAW_DEFAULTS["steering"]["gain_fwd_left"])
    gain_fwd_right: float = float(_RAW_DEFAULTS["steering"]["gain_fwd_right"])
    gain_rev_left: float = float(_RAW_DEFAULTS["steering"]["gain_rev_left"])
    gain_rev_right: float = float(_RAW_DEFAULTS["steering"]["gain_rev_right"])
    trim_rad: float = float(_RAW_DEFAULTS["steering"]["trim_rad"])
    deadzone: float = float(_RAW_DEFAULTS["steering"]["deadzone"])
    tau_s: float = float(_RAW_DEFAULTS["steering"]["tau_s"])
    rate_max_left_rad_s: float = float(_RAW_DEFAULTS["steering"]["rate_max_left_rad_s"])
    rate_max_right_rad_s: float = float(_RAW_DEFAULTS["steering"]["rate_max_right_rad_s"])
    delta_min_rad: float = float(_RAW_DEFAULTS["steering"]["delta_min_rad"])
    delta_max_rad: float = float(_RAW_DEFAULTS["steering"]["delta_max_rad"])


@dataclass(frozen=True)
class DrivetrainParams(JsonParams):
    """Asymmetric forward/reverse and 4-wheel drivetrain parameters."""

    gain_fwd: float = float(_RAW_DEFAULTS["drivetrain"]["gain_fwd"])
    gain_rev: float = float(_RAW_DEFAULTS["drivetrain"]["gain_rev"])
    reverse: bool = bool(_RAW_DEFAULTS["drivetrain"]["reverse"])
    deadzone: float = float(_RAW_DEFAULTS["drivetrain"]["deadzone"])
    tau_fwd_s: float = float(_RAW_DEFAULTS["drivetrain"]["tau_fwd_s"])
    tau_rev_s: float = float(_RAW_DEFAULTS["drivetrain"]["tau_rev_s"])
    delay_s: float = float(_RAW_DEFAULTS["drivetrain"]["delay_s"])
    u_min: float = float(_RAW_DEFAULTS["drivetrain"]["u_min"])
    u_max: float = float(_RAW_DEFAULTS["drivetrain"]["u_max"])
    k_torque: tuple[float, float, float, float] = _tuples(_RAW_DEFAULTS["drivetrain"]["k_torque"])
    b_emf: tuple[float, float, float, float] = _tuples(_RAW_DEFAULTS["drivetrain"]["b_emf"])
    t_max: tuple[float, float, float, float] = _tuples(_RAW_DEFAULTS["drivetrain"]["t_max"])
    torque_split: tuple[float, float, float, float] = _tuples(
        _RAW_DEFAULTS["drivetrain"]["torque_split"]
    )


def _coerce_subparam(cls: type[Any], val: Any) -> Any:
    if isinstance(val, dict):
        valid = {f.name for f in fields(cls)}
        return cls(**{k: _tuples(v) for k, v in val.items() if k in valid})
    return val if val is not None else cls()


def _apply_chassis_overrides(ch: ChassisParams, ov: dict[str, Any]) -> ChassisParams:
    kw: dict[str, Any] = {}
    if "wheelbase_m" in ov:
        wb = float(ov["wheelbase_m"])
        ratio = ch.l_f / max(ch.wheelbase, 1e-6)
        kw["l_f"] = wb * ratio
        kw["l_r"] = wb * (1.0 - ratio)
    if "track_m" in ov:
        ht = 0.5 * float(ov["track_m"])
        kw["y_mounts"] = (ht, -ht, -ht, ht)
    if "beacon_height_m" in ov:
        kw["beacon_height_m"] = float(ov["beacon_height_m"])
    return ChassisParams(**{**asdict(ch), **kw}) if kw else ch


def _apply_steering_overrides(st: SteeringParams, ov: dict[str, Any]) -> SteeringParams:
    kw: dict[str, Any] = {}
    if "max_steer_rad" in ov:
        ms = float(ov["max_steer_rad"])
        kw["max_steer_rad"] = ms
        kw["delta_max_rad"] = max(st.delta_max_rad, 2.5 * ms, 0.6)
        kw["delta_min_rad"] = min(st.delta_min_rad, -2.5 * ms, -0.6)
    if "steer_gain" in ov:
        sg = float(ov["steer_gain"])
        kw.setdefault("gain_fwd_left", sg)
        kw.setdefault("gain_fwd_right", sg)
    if "reverse_steer_gain" in ov:
        rsg = float(ov["reverse_steer_gain"])
        kw.setdefault("gain_rev_left", rsg)
        kw.setdefault("gain_rev_right", rsg)
    mapping = (
        ("steer_gain_fwd_left", "gain_fwd_left"),
        ("steer_gain_fwd_right", "gain_fwd_right"),
        ("steer_gain_rev_left", "gain_rev_left"),
        ("steer_gain_rev_right", "gain_rev_right"),
        ("steer_time_constant_s", "tau_s"),
        ("steer_deadzone", "deadzone"),
    )
    for src, dst in mapping:
        if src in ov:
            kw[dst] = float(ov[src])
    if "steer_rate_max_rad_s" in ov:
        sr = float(ov["steer_rate_max_rad_s"])
        kw["rate_max_left_rad_s"] = sr
        kw["rate_max_right_rad_s"] = sr
    return SteeringParams(**{**asdict(st), **kw}) if kw else st


def _apply_drivetrain_overrides(
    dt_p: DrivetrainParams, ti: TireContactParams, ov: dict[str, Any]
) -> tuple[DrivetrainParams, float | None, float | None, float | None]:
    kw: dict[str, Any] = {}
    if "reverse" in ov:
        rev = bool(ov["reverse"])
        kw["reverse"] = rev
        if not rev:
            kw["u_min"] = 0.0
    if "speed_delay_s" in ov:
        kw["delay_s"] = float(ov["speed_delay_s"])
    top_spd = float(ov["top_speed_mps"]) if "top_speed_mps" in ov else None
    if top_spd is not None:
        r_mean = max(float(np.mean(ti.radius_m)), 1e-4)
        kt_new = tuple(float(b * top_spd / r_mean) for b in dt_p.b_emf)
        kw["k_torque"] = kt_new
        kw["t_max"] = tuple(max(t, k) for t, k in zip(dt_p.t_max, kt_new, strict=True))
    spd_tau = float(ov["speed_time_constant_s"]) if "speed_time_constant_s" in ov else None
    max_acc = float(ov["max_accel_mps2"]) if "max_accel_mps2" in ov else None
    out_dt = DrivetrainParams(**{**asdict(dt_p), **kw}) if kw else dt_p
    return out_dt, top_spd, spd_tau, max_acc


@dataclass(frozen=True)
class RoverParams(JsonParams):
    """Complete asymmetric parameter bundle for ``RigidBodyNLRover`` and derived ``RoverROM``.

    Exposes derived reduced-order properties (``wheelbase_m``, ``track_m``, ``top_speed_mps``,
    ``max_steer_rad``, 4-quadrant ``steer_gain_*``, ``speed_time_constant_s``, ``max_accel_mps2``)
    analytically from the underlying chassis, steering, tire, and drivetrain physics.
    """

    chassis: ChassisParams = field(default_factory=ChassisParams)
    suspension: SuspensionParams = field(default_factory=SuspensionParams)
    tire: TireContactParams = field(default_factory=TireContactParams)
    steering: SteeringParams = field(default_factory=SteeringParams)
    drivetrain: DrivetrainParams = field(default_factory=DrivetrainParams)

    # Optional overrides when constructed via flat convenience kwargs in unit tests/planners
    _top_speed_override: float | None = field(default=None, repr=False, compare=False)
    _speed_tau_override: float | None = field(default=None, repr=False, compare=False)
    _max_accel_override: float | None = field(default=None, repr=False, compare=False)

    def __init__(
        self,
        chassis: ChassisParams | dict[str, Any] | None = None,
        suspension: SuspensionParams | dict[str, Any] | None = None,
        tire: TireContactParams | dict[str, Any] | None = None,
        steering: SteeringParams | dict[str, Any] | None = None,
        drivetrain: DrivetrainParams | dict[str, Any] | None = None,
        **flat_overrides: Any,
    ) -> None:
        """Initialize from nested subsystem dataclasses/dicts or flat convenience overrides."""
        ch = _coerce_subparam(ChassisParams, chassis)
        su = _coerce_subparam(SuspensionParams, suspension)
        ti = _coerce_subparam(TireContactParams, tire)
        st = _coerce_subparam(SteeringParams, steering)
        dt_p = _coerce_subparam(DrivetrainParams, drivetrain)

        top_spd_ov: float | None = None
        spd_tau_ov: float | None = None
        max_acc_ov: float | None = None
        if flat_overrides:
            ch = _apply_chassis_overrides(ch, flat_overrides)
            st = _apply_steering_overrides(st, flat_overrides)
            dt_p, top_spd_ov, spd_tau_ov, max_acc_ov = _apply_drivetrain_overrides(
                dt_p, ti, flat_overrides
            )

        object.__setattr__(self, "chassis", ch)
        object.__setattr__(self, "suspension", su)
        object.__setattr__(self, "tire", ti)
        object.__setattr__(self, "steering", st)
        object.__setattr__(self, "drivetrain", dt_p)
        object.__setattr__(self, "_top_speed_override", top_spd_ov)
        object.__setattr__(self, "_speed_tau_override", spd_tau_ov)
        object.__setattr__(self, "_max_accel_override", max_acc_ov)

    def to_json(self) -> str:
        """Serialize nested subsystem parameter dataclasses cleanly (excluding private caches)."""
        payload = {
            "chassis": asdict(self.chassis),
            "suspension": asdict(self.suspension),
            "tire": asdict(self.tire),
            "steering": asdict(self.steering),
            "drivetrain": asdict(self.drivetrain),
        }
        return json.dumps(payload)

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> Self:
        """Load nested or flat parameter dictionary."""
        if any(k in data for k in ("chassis", "suspension", "tire", "steering", "drivetrain")):
            nested = {
                k: data[k]
                for k in ("chassis", "suspension", "tire", "steering", "drivetrain")
                if k in data and isinstance(data[k], dict)
            }
            extras = {
                k: v
                for k, v in data.items()
                if k not in ("chassis", "suspension", "tire", "steering", "drivetrain")
            }
            return cls(**nested, **extras)
        return cls(**data)

    @classmethod
    def from_json(cls, text: str) -> Self:
        """Parse JSON text into ``RoverParams``."""
        return cls.from_dict(json.loads(text))

    @classmethod
    def from_yaml(cls, path: str | Path, section: str | None = None) -> Self:
        """Load params from a YAML file, optionally under a nested top-level key."""
        import yaml

        with Path.open(Path(path), encoding="utf-8") as f:
            raw = yaml.safe_load(f) or {}
        if section is not None:
            raw = raw[section]
        return cls.from_dict(raw)

    # --- Derived Reduced-Order Physical Properties ---

    @property
    def wheelbase_m(self) -> float:
        """Derived longitudinal wheelbase ``l_f + l_r`` (m)."""
        return self.chassis.wheelbase

    @property
    def track_m(self) -> float:
        """Derived mean axle track width (m)."""
        return self.chassis.mean_track

    @property
    def beacon_height_m(self) -> float:
        """Nominal height of ``base_link`` above flat ground (m)."""
        return self.chassis.beacon_height_m

    @property
    def max_steer_rad(self) -> float:
        """Reference steering scale (rad)."""
        return self.steering.max_steer_rad

    @property
    def steer_gain_fwd_left(self) -> float:
        """Forward-left steering quadrant gain."""
        return self.steering.gain_fwd_left

    @property
    def steer_gain_fwd_right(self) -> float:
        """Forward-right steering quadrant gain."""
        return self.steering.gain_fwd_right

    @property
    def steer_gain_rev_left(self) -> float:
        """Reverse-left steering quadrant gain."""
        return self.steering.gain_rev_left

    @property
    def steer_gain_rev_right(self) -> float:
        """Reverse-right steering quadrant gain."""
        return self.steering.gain_rev_right

    @property
    def steer_time_constant_s(self) -> float:
        """Steering first-order lag time constant (s)."""
        return self.steering.tau_s

    @property
    def steer_deadzone(self) -> float:
        """Smooth steering stick deadzone fraction."""
        return self.steering.deadzone

    @property
    def steer_rate_max_rad_s(self) -> float:
        """Mean steering rate limit (rad/s); 0 disables saturation."""
        vals = [
            v
            for v in (self.steering.rate_max_left_rad_s, self.steering.rate_max_right_rad_s)
            if v > 0.0
        ]
        return float(min(vals)) if vals else 0.0

    @property
    def reverse(self) -> bool:
        """Whether reverse throttle commands are enabled."""
        return self.drivetrain.reverse

    @property
    def speed_delay_s(self) -> float:
        """Drivetrain first-order delay state time constant (s)."""
        return self.drivetrain.delay_s

    @property
    def top_speed_mps(self) -> float:
        """Steady-state forward speed derived from motor torque, back-EMF, and wheel radii."""
        if self._top_speed_override is not None:
            return self._top_speed_override
        dt_p = self.drivetrain
        split = np.asarray(dt_p.torque_split, dtype=float)
        kt = np.asarray(dt_p.k_torque, dtype=float)
        bemf = np.asarray(dt_p.b_emf, dtype=float)
        r = self.tire.radii
        # Total steady-state tractive force balance: sum(split_i * (K_Ti * g_fwd - b_i * v / r_i) / r_i) = 0
        num = float(np.sum(split * kt * dt_p.gain_fwd / np.maximum(r, 1e-4)))
        den = float(np.sum(split * bemf / np.maximum(r * r, 1e-8))) + 0.5 * self.chassis.drag_coeff
        return num / max(den, 1e-6)

    @property
    def top_reverse_speed_mps(self) -> float:
        """Steady-state reverse speed magnitude derived from reverse drivetrain gain."""
        return self.top_speed_mps * (self.drivetrain.gain_rev / max(self.drivetrain.gain_fwd, 1e-6))

    @property
    def speed_time_constant_s(self) -> float:
        """Effective longitudinal velocity time constant derived from mass, inertia, and back-EMF."""
        if self._speed_tau_override is not None:
            return self._speed_tau_override
        dt_p = self.drivetrain
        r = self.tire.radii
        iw = np.asarray(self.tire.wheel_inertia, dtype=float)
        m_eff = self.chassis.mass_kg + float(np.sum(iw / np.maximum(r * r, 1e-8)))
        split = np.asarray(dt_p.torque_split, dtype=float)
        bemf = np.asarray(dt_p.b_emf, dtype=float)
        damping = float(np.sum(split * bemf / np.maximum(r * r, 1e-8))) + (
            self.chassis.drag_coeff * 0.5 * max(self.top_speed_mps, 1.0)
        )
        return (m_eff / max(damping, 0.2)) + dt_p.tau_fwd_s

    @property
    def max_accel_mps2(self) -> float:
        """Peak longitudinal acceleration limit; 0 disables smooth acceleration clamping."""
        if self._max_accel_override is not None:
            return self._max_accel_override
        return 0.0

    @property
    def lateral_yaw_bias_per_m(self) -> float:
        """Steady-state curvature pull (1/m) induced by steering trim and L/R drive asymmetry."""
        L = max(self.wheelbase_m, 1e-4)
        curv_trim = math.tan(self.steering.trim_rad) / L
        dt_p = self.drivetrain
        split = np.asarray(dt_p.torque_split, dtype=float)
        kt = np.asarray(dt_p.k_torque, dtype=float)
        f_wheel = split * kt / np.maximum(self.tire.radii, 1e-4)
        # Left wheels [fl=0, rl=3] vs Right wheels [fr=1, rr=2]
        f_left = float(f_wheel[0] + f_wheel[3])
        f_right = float(f_wheel[1] + f_wheel[2])
        f_tot = f_left + f_right
        asym_drive = (
            0.0 if f_tot < 1e-6 else 0.15 * (f_right - f_left) / (f_tot * max(self.track_m, 0.1))
        )
        return curv_trim + asym_drive


# ---------------------------------------------------------------------------
# Kinematics & Contact-Patch Mechanics for RigidBodyNLRover (35-State)
# ---------------------------------------------------------------------------


def ackermann_angles_and_rates(
    delta: float,
    delta_dot: float,
    chassis: ChassisParams,
) -> tuple[np.ndarray, np.ndarray]:
    """Map effective front steer ``(delta, delta_dot)`` to asymmetric per-wheel ``(delta_w, delta_w_dot)``."""
    L = max(chassis.wheelbase, 1e-6)
    y_fl = chassis.y_mounts[0]  # > 0 on left
    y_fr = chassis.y_mounts[1]  # < 0 on right
    tan_d = math.tan(max(-MAX_TAN_STEER_RAD, min(MAX_TAN_STEER_RAD, delta)))
    sec2_d = 1.0 + tan_d * tan_d

    denom_fl = L - y_fl * tan_d
    denom_fr = L - y_fr * tan_d
    delta_fl = math.atan2(L * tan_d, denom_fl)
    delta_fr = math.atan2(L * tan_d, denom_fr)

    dfl_dd = (L * L * sec2_d) / max(denom_fl * denom_fl + (L * tan_d) ** 2, 1e-12)
    dfr_dd = (L * L * sec2_d) / max(denom_fr * denom_fr + (L * tan_d) ** 2, 1e-12)

    delta_w = np.array([delta_fl, delta_fr, 0.0, 0.0], dtype=float)
    delta_w_dot = np.array([dfl_dd * delta_dot, dfr_dd * delta_dot, 0.0, 0.0], dtype=float)
    return delta_w, delta_w_dot


def wheel_hub_kinematics(
    p: np.ndarray,
    R_wb: np.ndarray,
    delta_s: np.ndarray,
    params: RoverParams,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Compute body-frame hub offsets ``w_b (4, 3)``, world positions ``w_w (4, 3)``, and strut axes ``e_s_b (4, 3)``."""
    r_mounts = params.chassis.mount_offsets
    R_bs = params.chassis.mount_rotations  # (4, 3, 3)
    delta_0 = np.asarray(params.suspension.delta_0, dtype=float)
    e_s_b = R_bs[:, :, 2]  # strut travel unit vector in B, shape (4, 3)
    w_b = r_mounts + (delta_s - delta_0)[:, None] * e_s_b
    w_w = p[None, :] + (w_b @ R_wb.T)
    return w_b, w_w, e_s_b


@dataclass(frozen=True)
class _WheelFrameKinematics:
    p: np.ndarray
    v: np.ndarray
    omega: np.ndarray
    R_wb: np.ndarray
    w_b: np.ndarray
    w_w: np.ndarray
    e_s_b: np.ndarray
    R_bt: np.ndarray
    delta_s_dot: np.ndarray
    delta_w_dot: np.ndarray


def sample_contact_patches(
    kin: _WheelFrameKinematics,
    surface: TerrainSurface,
    params: RoverParams,
) -> dict[str, Any]:
    """Discretized C-infinity elastic-foundation contact-patch quadrature over ``TerrainSurface``."""
    tire = params.tire
    c_local, weights = tire.sample_grid()  # (4, M, 3), (4, M)

    c_rel_b = np.einsum("nij,nmj->nmi", kin.R_bt, c_local)
    c_b = kin.w_b[:, None, :] + c_rel_b
    c_w = kin.p[None, None, :] + np.einsum("ij,nmj->nmi", kin.R_wb, c_b)

    steer_axes_b = params.chassis.mount_rotations[:, :, 2]  # (4, 3)
    steer_vel_b = np.cross(kin.delta_w_dot[:, None, None] * steer_axes_b[:, None, :], c_rel_b)
    v_c_b = (
        kin.v[None, None, :]
        + np.cross(kin.omega[None, None, :], c_b)
        + kin.delta_s_dot[:, None, None] * kin.e_s_b[:, None, :]
        + steer_vel_b
    )
    v_c_w = np.einsum("ij,nmj->nmi", kin.R_wb, v_c_b)

    # Query pluggable TerrainSurface across all (4, M, 2) candidate points
    sq = surface.query(c_w[..., :2], k_tire_n_per_m=np.asarray(tire.k_tire, dtype=float)[:, None])
    z_g = np.asarray(sq.z_effective, dtype=float)  # (4, M)
    n_g = np.asarray(sq.normal, dtype=float)  # (4, M, 3)

    radial = kin.w_w[:, None, :] - c_w
    n_w = radial / np.maximum(np.linalg.norm(radial, axis=-1, keepdims=True), 1e-9)

    xi_raw = n_g[..., 2] * (z_g - c_w[..., 2])
    xi_dot_raw = -np.sum(n_g * v_c_w, axis=-1)

    beta = np.log(2.0) / (tire.eps_r * tire.radii)[:, None]
    sp, sig = softplus_and_sigmoid(beta * xi_raw)
    xi = sp / beta
    xi_dot = sig * xi_dot_raw

    tp = sq.params
    p_n = np.maximum(tp.k_n * xi + tp.c_n * xi_dot, 0.0)
    f_n_pts = weights * p_n
    f_n_sum = np.sum(f_n_pts, axis=-1)
    F_n_w = np.sum(f_n_pts[..., None] * n_w, axis=1)

    c0_b = kin.w_b - tire.radii[:, None] * kin.R_bt[:, :, 2]
    c0_w = kin.p[None, :] + (c0_b @ kin.R_wb.T)

    denom = f_n_sum + tire.eps_c
    c_bar_w = (np.sum(f_n_pts[..., None] * c_w, axis=1) + tire.eps_c * c0_w) / denom[:, None]
    xi_bar = np.sum(f_n_pts * xi, axis=-1) / denom

    return {
        "F_n_w": F_n_w,
        "f_n_sum": f_n_sum,
        "c_bar_w": c_bar_w,
        "xi_bar": xi_bar,
        "terramech_params": tp,
    }


def contact_patch_slips(
    kin: _WheelFrameKinematics,
    omega_w: np.ndarray,
    c_bar_w: np.ndarray,
    xi_bar: np.ndarray,
    params: RoverParams,
) -> dict[str, np.ndarray]:
    """Compute body-frame contact lever arm, tire-frame velocity, and kinematic slips."""
    R_bw = kin.R_wb.T
    R_tb = np.swapaxes(kin.R_bt, 1, 2)

    c_bar_b = (c_bar_w - kin.p[None, :]) @ R_bw.T
    lever_from_hub_b = c_bar_b - kin.w_b

    steer_axes_b = params.chassis.mount_rotations[:, :, 2]
    steer_vel_b = np.cross(kin.delta_w_dot[:, None] * steer_axes_b, lever_from_hub_b)
    v_cbar_b = (
        kin.v[None, :]
        + np.cross(kin.omega[None, :], c_bar_b)
        + kin.delta_s_dot[:, None] * kin.e_s_b
        + steer_vel_b
    )

    v_cbar_t = np.einsum("nij,nj->ni", R_tb, v_cbar_b)
    v_wx, v_wy = v_cbar_t[:, 0], v_cbar_t[:, 1]

    v_eps = params.tire.v_eps
    r_w = np.maximum(np.linalg.norm(lever_from_hub_b, axis=-1) - xi_bar, 1e-3)
    alpha = -np.arctan2(v_wy, np.maximum(np.abs(v_wx), v_eps))
    kappa = (r_w * omega_w - v_wx) / np.maximum(
        np.maximum(np.abs(r_w * omega_w), np.abs(v_wx)), v_eps
    )
    return {
        "c_bar_b": c_bar_b,
        "v_wx": v_wx,
        "v_wy": v_wy,
        "r_w": r_w,
        "alpha": alpha,
        "kappa": kappa,
    }


# ---------------------------------------------------------------------------
# Full 35-State RigidBodyNLRover
# ---------------------------------------------------------------------------


class RigidBodyNLRover:
    """Asymmetric 35-state 6-DOF rigid-body rover with 4-corner suspension and contact-patch sampling.

    State ``x in R^35``:
      ``[p(3), q(4), v_B(3), omega_B(3), omega_w(4), kappa_hat(4), alpha_hat(4), delta_s(4), delta_s_dot(4), delta, u]``
    Input ``u_cmd in R^2``:
      ``[steer_stick, throttle_stick]`` in ``[-1, 1]``.
    """

    def __init__(
        self,
        params: RoverParams | None = None,
        surface: TerrainSurface | None = None,
    ) -> None:
        """Initialize the 35-state nonlinear rover with parameters and terrain surface."""
        self.params = params or RoverParams()
        self.surface: TerrainSurface = surface or FlatTerrainSurface()

    def clip_input(self, u: np.ndarray) -> np.ndarray:
        """Clamp RC stick commands to valid actuator bounds."""
        dt_p = self.params.drivetrain
        u0 = float(np.clip(u[0], -1.0, 1.0))
        u_lo = max(-1.0, dt_p.u_min) if dt_p.reverse else 0.0
        u1 = float(np.clip(u[1], u_lo, min(1.0, dt_p.u_max)))
        return np.array([u0, u1], dtype=float)

    def _actuator_rates(
        self, delta: float, u_eff: float, vx_b: float, u_c: np.ndarray
    ) -> tuple[float, float]:
        st = self.params.steering
        dt_p = self.params.drivetrain

        u_st_eff, _ = smooth_deadzone(float(u_c[0]), st.deadzone)
        g_st, _, _ = smooth_steer_gain_quad(
            vx_b,
            u_st_eff,
            st.gain_fwd_left,
            st.gain_fwd_right,
            st.gain_rev_left,
            st.gain_rev_right,
        )
        delta_target = float(
            np.clip(
                st.trim_rad + st.max_steer_rad * g_st * u_st_eff, st.delta_min_rad, st.delta_max_rad
            )
        )
        s_raw = (delta_target - delta) / st.tau_s
        delta_dot, _ = smooth_saturate_asym(s_raw, st.rate_max_right_rad_s, st.rate_max_left_rad_s)

        u_th_eff, _ = smooth_deadzone(float(u_c[1]), dt_p.deadzone)
        au_th = 0.5 * (1.0 + math.tanh(u_th_eff / DRIVE_BLEND_STICK))
        g_th = dt_p.gain_rev + au_th * (dt_p.gain_fwd - dt_p.gain_rev)
        tau_th = dt_p.tau_rev_s + au_th * (dt_p.tau_fwd_s - dt_p.tau_rev_s)
        u_dot = (g_th * u_th_eff - u_eff) / max(tau_th, 1e-4)
        return delta_dot, u_dot

    def _wheel_forces_and_spin(
        self,
        surf: TerrainSurface,
        patch: dict[str, Any],
        slips: dict[str, np.ndarray],
        kappa_hat: np.ndarray,
        alpha_hat: np.ndarray,
        omega_w: np.ndarray,
        u_eff: float,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        p_cfg = self.params
        fz_contact = np.linalg.norm(patch["F_n_w"], axis=-1)
        cq = surf.query(
            patch["c_bar_w"][:, :2],
            fz_n=fz_contact,
            kappa=kappa_hat,
            alpha=alpha_hat,
            k_tire_n_per_m=np.asarray(p_cfg.tire.k_tire, dtype=float),
        )
        F_wx_pac, F_wy = evaluate_pacejka_forces(
            kappa_hat,
            alpha_hat,
            fz_contact,
            cq.params,
            c_kappa_scale=np.asarray(p_cfg.tire.c_kappa_scale, dtype=float),
            c_alpha_scale=np.asarray(p_cfg.tire.c_alpha_scale, dtype=float),
            fz0_override=p_cfg.chassis.static_wheel_loads(),
        )
        comp_res = np.asarray(cq.compaction_res_n, dtype=float) * np.tanh(
            slips["v_wx"] / max(p_cfg.tire.v_eps, 0.05)
        )
        F_wx = F_wx_pac - comp_res
        dt_p = p_cfg.drivetrain
        split = np.asarray(dt_p.torque_split, dtype=float)
        kt = np.asarray(dt_p.k_torque, dtype=float)
        bemf = np.asarray(dt_p.b_emf, dtype=float)
        tmax = np.asarray(dt_p.t_max, dtype=float)
        T_drive = split * np.clip(kt * u_eff - bemf * omega_w, -tmax, tmax)
        omega_w_dot = (T_drive - slips["r_w"] * F_wx_pac) / np.asarray(
            p_cfg.tire.wheel_inertia, dtype=float
        )
        return fz_contact, F_wx, F_wy, T_drive, omega_w_dot

    def dynamics(
        self,
        x: np.ndarray,
        u_cmd: np.ndarray,
        *,
        surface: TerrainSurface | None = None,
        return_aux: bool = False,
    ) -> np.ndarray | tuple[np.ndarray, dict[str, np.ndarray]]:
        """Continuous-time state derivative ``dx/dt = f(x, u_cmd)`` in ``R^35``."""
        surf = self.surface if surface is None else surface
        p_cfg = self.params
        u_c = self.clip_input(u_cmd)

        p, q = x[IP], quat_normalize(x[IQ])
        v, omega, omega_w = x[IV_B], x[IOMEGA_B], x[IOMEGA_W]
        kappa_hat, alpha_hat = x[IKAPPA], x[IALPHA]
        delta_s, delta_s_dot = x[IDELTA_S], x[IDELTA_S_DOT]
        delta, u_eff = float(x[IDELTA_NL]), float(x[IU_NL])

        delta_dot, u_dot = self._actuator_rates(delta, u_eff, float(v[0]), u_c)
        R_wb = quat_to_rotmat(q)
        R_bw = R_wb.T
        delta_w, delta_w_dot = ackermann_angles_and_rates(delta, delta_dot, p_cfg.chassis)
        R_bt = np.einsum("nij,njk->nik", p_cfg.chassis.mount_rotations, rotz_batch(delta_w))
        w_b, w_w, e_s_b = wheel_hub_kinematics(p, R_wb, delta_s, p_cfg)

        kin = _WheelFrameKinematics(
            p, v, omega, R_wb, w_b, w_w, e_s_b, R_bt, delta_s_dot, delta_w_dot
        )
        patch = sample_contact_patches(kin, surf, p_cfg)
        slips = contact_patch_slips(kin, omega_w, patch["c_bar_w"], patch["xi_bar"], p_cfg)

        m_u = np.asarray(p_cfg.suspension.m_u, dtype=float)
        g_b = R_bw @ np.array([0.0, 0.0, -p_cfg.chassis.gravity], dtype=float)
        F_n_s = np.sum((patch["F_n_w"] @ R_bw.T) * e_s_b, axis=-1)
        F_s = p_cfg.suspension.strut_force(delta_s, delta_s_dot)
        delta_s_ddot = (F_n_s - F_s) / m_u + (e_s_b @ g_b)

        fz_contact, F_wx, F_wy, T_drive, omega_w_dot = self._wheel_forces_and_spin(
            surf, patch, slips, kappa_hat, alpha_hat, omega_w, u_eff
        )
        relax_rate = np.maximum(np.abs(slips["v_wx"]), p_cfg.tire.v_eps) / np.asarray(
            p_cfg.tire.sigma_l, dtype=float
        )
        kappa_hat_dot = relax_rate * (slips["kappa"] - kappa_hat)
        alpha_hat_dot = relax_rate * (slips["alpha"] - alpha_hat)

        # Each corner transmits strut force F_s along e_s_b plus lateral/longitudinal strut reaction
        # F_n_b - F_n_s * e_s_b; on flat ground with tilted chassis (e.g. asymmetric springs),
        # normal contact acts along world +z = R_bw @ e_z_w rather than body +z:
        f_planar_t = np.stack((F_wx, F_wy, np.zeros(NW, dtype=float)), axis=-1)
        F_n_b = patch["F_n_w"] @ R_bw.T
        n_n_b = F_n_b / np.maximum(np.linalg.norm(F_n_b, axis=-1, keepdims=True), 1e-9)
        cos_ns = np.maximum(np.sum(n_n_b * e_s_b, axis=-1, keepdims=True), 0.25)
        f_w_b = np.einsum("nij,nj->ni", R_bt, f_planar_t) + (F_s[:, None] / cos_ns) * n_n_b
        F_veh_b = np.sum(f_w_b, axis=0) - p_cfg.chassis.drag_coeff * float(np.linalg.norm(v)) * v
        M_veh_b = np.sum(np.cross(slips["c_bar_b"], f_w_b), axis=0)

        v_dot = (F_veh_b / p_cfg.chassis.mass_kg) + g_b - np.cross(omega, v)
        J = p_cfg.chassis.inertia_matrix
        omega_dot = p_cfg.chassis.inertia_inv @ (M_veh_b - np.cross(omega, J @ omega))

        dx = np.empty(NX_NL, dtype=float)
        dx[IP] = R_wb @ v
        dx[IQ] = quat_derivative(q, omega)
        dx[IV_B], dx[IOMEGA_B], dx[IOMEGA_W] = v_dot, omega_dot, omega_w_dot
        dx[IKAPPA], dx[IALPHA] = kappa_hat_dot, alpha_hat_dot
        dx[IDELTA_S], dx[IDELTA_S_DOT] = delta_s_dot, delta_s_ddot
        dx[IDELTA_NL], dx[IU_NL] = delta_dot, u_dot

        if not return_aux:
            return dx

        return dx, {
            "delta_w": delta_w,
            "F_n_w": patch["F_n_w"],
            "fz_contact": fz_contact,
            "F_s": F_s,
            "F_wx": F_wx,
            "F_wy": F_wy,
            "c_bar_w": patch["c_bar_w"],
            "xi_bar": patch["xi_bar"],
            "kappa": slips["kappa"],
            "alpha": slips["alpha"],
            "T_drive": T_drive,
        }

    def step(
        self,
        x: np.ndarray,
        u_cmd: np.ndarray,
        dt: float,
        *,
        surface: TerrainSurface | None = None,
        n_substeps: int | None = None,
    ) -> np.ndarray:
        """Sub-stepped fixed-step RK4 integrator with unit-quaternion normalization."""
        if dt <= 0.0:
            out = np.asarray(x, dtype=float).copy()
            out[IQ] = quat_normalize(out[IQ])
            return out
        surf = self.surface if surface is None else surface
        n_sub = max(1, math.ceil(dt / 0.002)) if n_substeps is None else max(1, int(n_substeps))
        h = float(dt) / n_sub
        cur = np.asarray(x, dtype=float).copy()
        cur[IQ] = quat_normalize(cur[IQ])
        u = self.clip_input(u_cmd)
        for _ in range(n_sub):
            k1 = self.dynamics(cur, u, surface=surf)
            y2 = cur + 0.5 * h * k1  # type: ignore[operator]
            y2[IQ] = quat_normalize(y2[IQ])
            k2 = self.dynamics(y2, u, surface=surf)
            y3 = cur + 0.5 * h * k2  # type: ignore[operator]
            y3[IQ] = quat_normalize(y3[IQ])
            k3 = self.dynamics(y3, u, surface=surf)
            y4 = cur + h * k3  # type: ignore[operator]
            y4[IQ] = quat_normalize(y4[IQ])
            k4 = self.dynamics(y4, u, surface=surf)
            cur = cur + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)  # type: ignore[operator]
            cur[IQ] = quat_normalize(cur[IQ])
        return cur

    def linearize_tangent(
        self,
        x: np.ndarray,
        u_cmd: np.ndarray,
        dt: float,
        *,
        surface: TerrainSurface | None = None,
        eps: float = 1e-6,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Discrete tangent-space Jacobians ``F in R^{34x34}`` and ``G in R^{34x2}`` on ``SO(3) x R^31``."""
        surf = self.surface if surface is None else surface
        u_c = self.clip_input(u_cmd)
        F = np.empty((NDX_NL, NDX_NL), dtype=float)
        for j in range(NDX_NL):
            d = np.zeros(NDX_NL, dtype=float)
            d[j] = eps
            xp = self.step(boxplus_nl(x, d), u_c, dt, surface=surf)
            xm = self.step(boxplus_nl(x, -d), u_c, dt, surface=surf)
            F[:, j] = boxminus_nl(xp, xm) / (2.0 * eps)

        G_mat = np.empty((NDX_NL, NU), dtype=float)
        for j in range(NU):
            du = np.zeros(NU, dtype=float)
            du[j] = eps
            xp = self.step(x, u_c + du, dt, surface=surf)
            xm = self.step(x, u_c - du, dt, surface=surf)
            G_mat[:, j] = boxminus_nl(xp, xm) / (2.0 * eps)
        return F, G_mat

    def at_rest(
        self,
        x_m: float = 0.0,
        y_m: float = 0.0,
        yaw_rad: float = 0.0,
        *,
        surface: TerrainSurface | None = None,
    ) -> np.ndarray:
        """Solve static 6-DOF equilibrium ``(pz, roll, pitch, delta_s[4])`` for asymmetric loads/terrain."""
        surf = self.surface if surface is None else surface
        ch = self.params.chassis
        su = self.params.suspension
        ti = self.params.tire

        sq0 = surf.query(np.array([x_m, y_m], dtype=float))
        gx, gy = float(sq0.grad[0]), float(sq0.grad[1])
        cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
        pitch0 = math.atan(-(gx * cy + gy * sy))
        roll0 = math.atan(-gx * sy + gy * cy)

        static_loads = ch.static_wheel_loads()
        ks = np.asarray(su.k_s, dtype=float)
        ds0 = static_loads / np.maximum(ks, 1e-3)
        r_mean = float(np.mean(ti.radii))
        h_mean = float(np.mean(ch.h_mounts))
        d0_mean = float(np.mean(su.delta_0))
        ds_mean = float(np.mean(ds0))
        pz0 = float(sq0.z_effective) + r_mean - (h_mean + ds_mean - d0_mean)

        def residual(vars7: np.ndarray) -> np.ndarray:
            pz_v, rl_v, pt_v = float(vars7[0]), float(vars7[1]), float(vars7[2])
            ds_v = vars7[3:7]
            st = np.zeros(NX_NL, dtype=float)
            st[IP] = [x_m, y_m, pz_v]
            st[IQ] = quat_from_rpy(rl_v, pt_v, yaw_rad)
            st[IDELTA_S] = ds_v
            dx = self.dynamics(st, np.zeros(2), surface=surf)
            # Equilibrium requires v_dot[2] (heave), omega_dot[0:2] (roll/pitch), and delta_s_ddot[0:4] == 0
            return np.concatenate(([dx[9]], dx[10:12], dx[29:33]))  # type: ignore[index]

        init7 = np.concatenate(([pz0, roll0, pitch0], ds0))
        sol = least_squares(residual, init7, xtol=1e-9, ftol=1e-9, max_nfev=80)
        pz_f, rl_f, pt_f = float(sol.x[0]), float(sol.x[1]), float(sol.x[2])
        ds_f = sol.x[3:7]

        x0 = np.zeros(NX_NL, dtype=float)
        x0[IP] = [x_m, y_m, pz_f]
        x0[IQ] = quat_from_rpy(rl_f, pt_f, yaw_rad)
        x0[IDELTA_S] = ds_f
        return x0

    def beacon_pose(self, x: np.ndarray) -> np.ndarray:
        """World-frame 6-DoF pose ``[px, py, pz, roll, pitch, yaw]`` of ``base_link`` (beacon frame)."""
        ch = self.params.chassis
        R_wb = quat_to_rotmat(x[IQ])
        p_b = np.asarray(ch.p_beacon_b, dtype=float)
        pos_w = x[IP] + R_wb @ p_b
        R_w_bcn = R_wb @ ch.beacon_rot_b
        roll = math.atan2(float(R_w_bcn[2, 1]), float(R_w_bcn[2, 2]))
        pitch = math.asin(max(-1.0, min(1.0, float(-R_w_bcn[2, 0]))))
        yaw = math.atan2(float(R_w_bcn[1, 0]), float(R_w_bcn[0, 0]))
        return np.array([pos_w[0], pos_w[1], pos_w[2], roll, pitch, yaw], dtype=float)

    def project_to_rom(self, x: np.ndarray) -> np.ndarray:
        """Project 35-state ``x`` onto the 9-state ``RoverROM`` state at ``base_link``."""
        pose6 = self.beacon_pose(x)
        x_rom = np.zeros(NX, dtype=float)
        x_rom[:6] = pose6
        x_rom[IV] = float(x[IV_B][0])
        x_rom[ISTEER] = float(x[IDELTA_NL])
        x_rom[IV_LAG] = float(x[IU_NL])
        return x_rom

    def lift_from_rom(
        self, x_rom: np.ndarray, *, surface: TerrainSurface | None = None
    ) -> np.ndarray:
        """Lift a 9-state ``RoverROM`` vector to a consistent 35-state ``RigidBodyNLRover`` state."""
        x35 = self.at_rest(float(x_rom[IX]), float(x_rom[IY]), float(x_rom[IYAW]), surface=surface)
        v_fwd = float(x_rom[IV])
        steer = float(x_rom[ISTEER])
        u_eff = float(x_rom[IV_LAG])
        x35[IV_B] = [v_fwd, 0.0, 0.0]
        yaw_rate = (
            v_fwd
            * math.tan(max(-MAX_TAN_STEER_RAD, min(MAX_TAN_STEER_RAD, steer)))
            / max(self.params.wheelbase_m, 1e-4)
        )
        x35[IOMEGA_B] = [0.0, 0.0, yaw_rate]
        x35[IOMEGA_W] = v_fwd / np.maximum(self.params.tire.radii, 1e-4)
        x35[IDELTA_NL] = steer
        x35[IU_NL] = u_eff
        return x35

    def derive_rom(self, surface: TerrainSurface | None = None) -> RoverROM:
        """Derive the reduced-order ``RoverROM`` directly from this rover's parameters and surface."""
        return RoverROM(self.params, surface=self.surface if surface is None else surface)


# ---------------------------------------------------------------------------
# Derived Reduced-Order Model (RoverROM, NX = 9)
# ---------------------------------------------------------------------------


class RoverROM:
    """Terrain-coupled asymmetric Reduced-Order Model derived from ``RigidBodyNLRover``.

    Retains fast analytical continuous/discrete Jacobians for real-time 20 Hz iLQR planning
    and 30 Hz EKF propagation while inheriting 4-quadrant steering asymmetries, forward/reverse
    drivetrain curves, steering trim / L-R drive curvature bias, and terrain slope coupling
    directly from ``RoverParams``.

    State ``x = [px, py, pz, roll, pitch, yaw, v, steer_rad, u_v_lag]`` (in ``base_link``).
    Input ``u = [steer_stick, throttle_stick]`` in ``[-1, 1]``.
    """

    def __init__(
        self,
        params: RoverParams | None = None,
        surface: TerrainSurface | None = None,
    ) -> None:
        """Initialize the derived ROM from ``RoverParams`` and optional ``TerrainSurface``."""
        self.params = params or RoverParams()
        self.surface: TerrainSurface | None = surface

    def clip_input(self, u: np.ndarray) -> np.ndarray:
        """Clamp RC stick commands to valid actuator bounds."""
        p = self.params
        steer = np.clip(u[0], -1.0, 1.0)
        throttle = np.clip(u[1], -1.0 if p.reverse else 0.0, 1.0)
        return np.array([steer, throttle], dtype=float)

    def settle_on_surface(self, x: np.ndarray, surface: TerrainSurface | None = None) -> np.ndarray:
        """Project ``(pz, roll, pitch)`` onto ``surface`` ``z_effective`` and ``normal``."""
        surf = self.surface if surface is None else surface
        out = np.asarray(x, dtype=float).copy()
        if surf is None:
            return out
        sq = surf.query(np.array([float(out[IX]), float(out[IY])], dtype=float))
        gx, gy = float(sq.grad[0]), float(sq.grad[1])
        cy, sy = math.cos(float(out[IYAW])), math.sin(float(out[IYAW]))
        # Nose-up pitch > 0 when climbing (dz/ds > 0 -> pitch = +atan(dz/ds) for RoverROM convention)
        out[IPITCH] = math.atan(gx * cy + gy * sy)
        out[IROLL] = math.atan(-gx * sy + gy * cy)
        out[IZ] = float(sq.z_effective) + self.params.beacon_height_m
        return out

    def _drive_profile(self, u_v_eff: float) -> tuple[float, float]:
        """Smooth asymmetric forward/reverse steady-state speed target and derivative ``(v_cmd, dv_cmd/du)``."""
        p = self.params
        v_fwd = p.top_speed_mps
        v_rev = p.top_reverse_speed_mps
        if abs(v_fwd - v_rev) < 1e-12:
            return v_fwd * u_v_eff, v_fwd
        th = math.tanh(u_v_eff / DRIVE_BLEND_STICK)
        au = 0.5 * (1.0 + th)
        dau = 0.5 * (1.0 - th * th) / DRIVE_BLEND_STICK
        v_scale = v_rev + au * (v_fwd - v_rev)
        return v_scale * u_v_eff, v_scale + dau * (v_fwd - v_rev) * u_v_eff

    def dynamics(self, x: np.ndarray, u: np.ndarray) -> np.ndarray:
        """Continuous-time dynamics ``dx/dt = f(x, u)`` in ``R^9``."""
        p = self.params
        u_c = self.clip_input(u)

        pitch = float(x[IPITCH])
        yaw = float(x[IYAW])
        v = float(x[IV])
        steer = float(x[ISTEER])
        v_lag = float(x[IV_LAG])
        steer_eff = float(np.clip(steer, -MAX_TAN_STEER_RAD, MAX_TAN_STEER_RAD))

        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)

        u_steer_eff, _ = smooth_deadzone(float(u_c[0]), p.steer_deadzone)
        u_th_eff, _ = smooth_deadzone(float(u_c[1]), p.drivetrain.deadzone)
        u_v_eff = v_lag if p.speed_delay_s > 0.0 else u_th_eff
        v_target, _ = self._drive_profile(u_v_eff)

        a_raw = (v_target - v) / p.speed_time_constant_s
        a_drive, _ = smooth_saturate(a_raw, p.max_accel_mps2)

        g_steer, _, _ = smooth_steer_gain_quad(
            v,
            u_steer_eff,
            p.steer_gain_fwd_left,
            p.steer_gain_fwd_right,
            p.steer_gain_rev_left,
            p.steer_gain_rev_right,
        )
        s_target = p.steering.trim_rad + p.max_steer_rad * g_steer * u_steer_eff
        s_raw = (s_target - steer) / p.steer_time_constant_s
        s_dot, _ = smooth_saturate(s_raw, p.steer_rate_max_rad_s)

        curv = math.tan(steer_eff) / p.wheelbase_m + p.lateral_yaw_bias_per_m

        dx = np.zeros(NX, dtype=float)
        dx[IX] = v * cp * cy
        dx[IY] = v * cp * sy
        dx[IZ] = v * sp
        dx[IYAW] = v * curv
        dx[IV] = a_drive - p.chassis.gravity * sp
        dx[ISTEER] = s_dot
        if p.speed_delay_s > 0.0:
            dx[IV_LAG] = (u_th_eff - v_lag) / p.speed_delay_s
        return dx

    def step(
        self,
        x: np.ndarray,
        u: np.ndarray,
        dt: float,
        *,
        surface: TerrainSurface | None = None,
    ) -> np.ndarray:
        """Propagate state forward by ``dt`` with held command ``u`` (and settle if ``surface`` set)."""
        u_c = self.clip_input(u)
        sol = solve_ivp(
            fun=lambda _t, y: self.dynamics(y, u_c),
            t_span=(0.0, float(dt)),
            y0=np.asarray(x, dtype=float),
            method="RK45",
            rtol=1e-8,
            atol=1e-10,
            t_eval=(float(dt),),
        )
        if not sol.success:
            raise RuntimeError(sol.message)
        x_next = sol.y[:, -1].copy()
        x_next[IROLL] = float(wrap_pi(x_next[IROLL]))
        x_next[IPITCH] = float(wrap_pi(x_next[IPITCH]))
        x_next[IYAW] = float(wrap_pi(x_next[IYAW]))
        surf = self.surface if surface is None else surface
        if surf is not None:
            x_next = self.settle_on_surface(x_next, surf)
        return x_next

    def continuous_jacobians(self, x: np.ndarray, u: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Analytical continuous-time Jacobians ``A = df/dx (9x9)`` and ``B = df/du (9x2)``."""
        p = self.params
        u_c = self.clip_input(u)
        pitch = float(x[IPITCH])
        yaw = float(x[IYAW])
        v = float(x[IV])
        steer = float(np.clip(x[ISTEER], -MAX_TAN_STEER_RAD, MAX_TAN_STEER_RAD))
        v_lag = float(x[IV_LAG])

        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)
        cs = math.cos(steer)

        u_steer_eff, d_dz_st = smooth_deadzone(float(u_c[0]), p.steer_deadzone)
        u_th_eff, d_dz_th = smooth_deadzone(float(u_c[1]), p.drivetrain.deadzone)
        u_v_eff = v_lag if p.speed_delay_s > 0.0 else u_th_eff
        v_target, dv_target_du = self._drive_profile(u_v_eff)
        a_raw = (v_target - v) / p.speed_time_constant_s
        _, s_a = smooth_saturate(a_raw, p.max_accel_mps2)

        g_steer, dg_dv, dg_du = smooth_steer_gain_quad(
            v,
            u_steer_eff,
            p.steer_gain_fwd_left,
            p.steer_gain_fwd_right,
            p.steer_gain_rev_left,
            p.steer_gain_rev_right,
        )
        s_target = p.steering.trim_rad + p.max_steer_rad * g_steer * u_steer_eff
        s_raw = (s_target - float(x[ISTEER])) / p.steer_time_constant_s
        _, s_d = smooth_saturate(s_raw, p.steer_rate_max_rad_s)

        curv = math.tan(steer) / p.wheelbase_m + p.lateral_yaw_bias_per_m

        A = np.zeros((NX, NX), dtype=float)
        A[IX, IPITCH] = -v * sp * cy
        A[IX, IYAW] = -v * cp * sy
        A[IX, IV] = cp * cy

        A[IY, IPITCH] = -v * sp * sy
        A[IY, IYAW] = v * cp * cy
        A[IY, IV] = cp * sy

        A[IZ, IPITCH] = v * cp
        A[IZ, IV] = sp

        A[IYAW, IV] = curv
        A[IYAW, ISTEER] = v / (p.wheelbase_m * cs * cs)

        A[IV, IPITCH] = -p.chassis.gravity * cp
        A[IV, IV] = -s_a / p.speed_time_constant_s

        A[ISTEER, IV] = (s_d * p.max_steer_rad * dg_dv * u_steer_eff) / p.steer_time_constant_s
        A[ISTEER, ISTEER] = -s_d / p.steer_time_constant_s

        B = np.zeros((NX, NU), dtype=float)
        B[ISTEER, 0] = (
            s_d * p.max_steer_rad * (g_steer + dg_du * u_steer_eff) / p.steer_time_constant_s
        ) * d_dz_st
        if p.speed_delay_s > 0.0:
            A[IV, IV_LAG] = s_a * dv_target_du / p.speed_time_constant_s
            A[IV_LAG, IV_LAG] = -1.0 / p.speed_delay_s
            B[IV_LAG, 1] = d_dz_th / p.speed_delay_s
        else:
            B[IV, 1] = (s_a * dv_target_du / p.speed_time_constant_s) * d_dz_th

        return A, B

    def linearize(self, x: np.ndarray, u: np.ndarray, dt: float) -> tuple[np.ndarray, np.ndarray]:
        """Exact block matrix exponential discretization ``(F, G)``."""
        A, B = self.continuous_jacobians(x, u)
        aug = np.zeros((NX + NU, NX + NU), dtype=float)
        aug[:NX, :NX] = A * float(dt)
        aug[:NX, NX:] = B * float(dt)
        em = expm(aug)
        return em[:NX, :NX], em[:NX, NX:]


# Alias ``Rover`` to ``RoverROM`` for planner & fast discrete modules
Rover = RoverROM


class CommandSlew:
    """Per-step stick rate limit."""

    def __init__(self, rate_per_s: float, dt: float) -> None:
        """Initialize the command slew limiter with a rate limit and the step time."""
        self._step = np.inf if rate_per_s <= 0.0 else rate_per_s * dt
        self._u = np.zeros(NU, dtype=float)

    def push(self, u: np.ndarray) -> np.ndarray:
        """Clamp per-step stick change and return the slewed command."""
        target = np.asarray(u, dtype=float)
        self._u = self._u + np.clip(target - self._u, -self._step, self._step)
        return self._u.copy()
