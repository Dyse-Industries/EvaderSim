"""35-DOF terrain-aware rover model extracted from ``analysis/notebooks/01_rover.ipynb``."""

from __future__ import annotations

import functools
from typing import Self

import numpy as np
from pydantic import Field, NonNegativeFloat, PositiveFloat, model_validator
from scipy.spatial.transform import Rotation
from scipy.special import expit

from evader_py.estimation.description import DEFAULT_ROVER_MODEL, PARAMS_DIR
from evader_py.evader_model import EvaderModel
from evader_py.terrain import FLAT_SURFACE, TerramechanicSurface

NUM_WHEELS = 4
G = 9.81

# State slices for x in R^35:
# [p(3), q(4), v(3), omega(3), omega_w(4), kappa_hat(4), alpha_hat(4),
#  delta_s(4), delta_s_dot(4), delta(1), u(1)]
IP = slice(0, 3)
IQ = slice(3, 7)  # scalar-first quaternion [qw, qx, qy, qz]
IV = slice(7, 10)
IOMEGA = slice(10, 13)
IOMEGA_W = slice(13, 17)
IKAPPA = slice(17, 21)
IALPHA = slice(21, 25)
IDELTA_S = slice(25, 29)
IDELTA_S_DOT = slice(29, 33)
IDELTA = 33
IU = 34
NX = 35
NU = 2  # [delta_cmd, u_cmd]


class SuspensionParams(EvaderModel):
    """Quarter-car 2-DOF suspension parameters."""

    k_s: PositiveFloat = 800.0  # spring stiffness (N/m)
    c_s: NonNegativeFloat = 45.0  # damping (N*s/m)
    delta_0: PositiveFloat = 0.08  # nominal strut length (m)
    m_u: PositiveFloat = 0.25  # unsprung hub mass (kg)


class TireParams(EvaderModel):
    """Quarter-car physical tire parameters."""

    radius_m: PositiveFloat = 0.065  # unloaded R_{0,i} (m)
    width_m: PositiveFloat = 0.055  # tire width b_w (m)
    wheel_inertia: PositiveFloat = 0.0012  # effective spin inertia I_w (kg*m^2)
    sigma_l: PositiveFloat = 0.08  # tire relaxation length (m)
    v_eps: PositiveFloat = 0.10  # standstill slip regularization speed (m/s)


class SamplerParams(EvaderModel):
    """Shared contact-patch quadrature and numerical regularization parameters."""

    n_theta: int = Field(5, ge=2)  # arc samples per wheel
    n_y: int = Field(3, ge=2)  # lateral samples per wheel
    theta_max_rad: float = Field(0.45, gt=0.0, lt=0.5 * np.pi)  # half-arc span around -z_T (rad)
    eps_r: PositiveFloat = 0.02  # dimensionless softplus sharpness fraction
    eps_c: PositiveFloat = 1e-3  # liftoff center-of-pressure regularization (N)

    @property
    def num_samples(self) -> int:
        """Total contact patch samples per wheel."""
        return self.n_theta * self.n_y


class SteeringParams(EvaderModel):
    """First-order steering actuator lag and limits."""

    gain: PositiveFloat = 1.0  # K_delta
    tau_s: PositiveFloat = 0.08  # T_delta (s)
    delta_min_rad: float = -0.45
    delta_max_rad: PositiveFloat = 0.45

    @model_validator(mode="after")
    def _limits_are_symmetric(self) -> Self:
        if self.delta_min_rad != -self.delta_max_rad:
            raise ValueError("delta_min_rad must equal -delta_max_rad: one stick scale serves both")
        return self


class DrivetrainParams(EvaderModel):
    """First-order drivetrain lag and linear motor-torque parameters."""

    gain: PositiveFloat = 1.0  # K_u
    tau_s: PositiveFloat = 0.12  # T_u (s)
    u_max: float = Field(1.0, gt=0.0, le=1.0)  # symmetric throttle saturation
    k_torque: PositiveFloat = 4.5  # lumped wheel-side torque gain K_T (N*m)
    b_emf: NonNegativeFloat = 0.08  # lumped back-EMF damping b_omega (N*m*s/rad)
    t_max: PositiveFloat = 4.0  # ESC drive torque limit T_max (N*m)
    torque_split: tuple[NonNegativeFloat, NonNegativeFloat, NonNegativeFloat, NonNegativeFloat] = (
        0.25,
        0.25,
        0.25,
        0.25,
    )  # AWD split

    @model_validator(mode="after")
    def _split_sums_to_one(self) -> Self:
        if not np.isclose(sum(self.torque_split), 1.0):
            raise ValueError(f"torque_split must sum to 1, got {sum(self.torque_split)}")
        return self


class ChassisParams(EvaderModel):
    """6-DOF rigid-body chassis with per-corner suspension/tire configs [fl, fr, rr, rl]."""

    mass_kg: PositiveFloat = 4.5  # whole vehicle, hubs included (kg)
    inertia_diag: tuple[PositiveFloat, PositiveFloat, PositiveFloat] = (
        0.045,
        0.085,
        0.110,
    )  # (Ixx, Iyy, Izz) kg*m^2
    l_f: PositiveFloat = 0.164  # COG to front axle (m)
    l_r: PositiveFloat = 0.164  # COG to rear axle (m)
    t_f: PositiveFloat = 0.260  # front track width (m)
    t_r: PositiveFloat = 0.260  # rear track width (m)
    h_f: float = -0.020  # front strut mount z in B (m)
    h_r: float = -0.020  # rear strut mount z in B (m)
    drag_coeff: NonNegativeFloat = 0.15  # lumped aerodynamic/viscous drag (N/(m/s)^2)
    gravity: PositiveFloat = G

    suspensions: tuple[SuspensionParams, SuspensionParams, SuspensionParams, SuspensionParams] = (
        Field(default_factory=lambda: (SuspensionParams(),) * NUM_WHEELS)
    )
    tires: tuple[TireParams, TireParams, TireParams, TireParams] = Field(
        default_factory=lambda: (TireParams(),) * NUM_WHEELS
    )
    tire_sampler: SamplerParams = Field(default_factory=SamplerParams)
    steering: SteeringParams = Field(default_factory=SteeringParams)
    drivetrain: DrivetrainParams = Field(default_factory=DrivetrainParams)

    @classmethod
    def from_robot(cls, robot: str) -> Self:
        """The 35-state parameters in ``assets/params/<robot>.json``."""
        return cls.load(PARAMS_DIR / f"{robot}.json")

    @model_validator(mode="after")
    def _is_physical(self) -> Self:
        if 2.0 * max(self.inertia_diag) > sum(self.inertia_diag):
            raise ValueError(f"no rigid body has inertia_diag {self.inertia_diag}")

        steer = self.steering.gain * self.steering.delta_max_rad
        limit = float(np.arctan(2.0 * self.wheelbase / self.t_f))
        if steer >= limit:
            raise ValueError(
                f"steering reaches {steer:.3f} rad; the inner wheel passes 90 deg at {limit:.3f}"
            )

        if self.sprung_mass_kg <= 0.0:
            raise ValueError(f"the hubs outweigh the vehicle: mass_kg {self.mass_kg}")
        axle_n = 0.5 * self.sprung_mass_kg * self.gravity / self.wheelbase
        loads = axle_n * np.array([self.l_r, self.l_r, self.l_f, self.l_f])
        if np.any(loads / self.k_s >= self.delta_0):
            raise ValueError("a strut is fully compressed by the static load")
        return self

    @property
    def wheelbase(self) -> float:
        """Total wheelbase ``l_f + l_r`` (m)."""
        return self.l_f + self.l_r

    @property
    def sprung_mass_kg(self) -> float:
        """Mass the struts carry: the vehicle less its four hubs (kg)."""
        return self.mass_kg - sum(s.m_u for s in self.suspensions)

    @functools.cached_property
    def inertia_matrix(self) -> np.ndarray:
        """Diagonal 3x3 chassis inertia matrix (kg*m^2)."""
        return np.diag(self.inertia_diag)

    @functools.cached_property
    def inertia_inv(self) -> np.ndarray:
        """Inverse 3x3 chassis inertia matrix."""
        return np.diag(1.0 / np.asarray(self.inertia_diag, dtype=float))

    @functools.cached_property
    def mount_offsets(self) -> np.ndarray:
        """Strut mount positions r_i in B, shape (4, 3) for [fl, fr, rr, rl]."""
        return np.array(
            [
                [self.l_f, 0.5 * self.t_f, self.h_f],
                [self.l_f, -0.5 * self.t_f, self.h_f],
                [-self.l_r, -0.5 * self.t_r, self.h_r],
                [-self.l_r, 0.5 * self.t_r, self.h_r],
            ],
            dtype=float,
        )

    @functools.cached_property
    def k_s(self) -> np.ndarray:
        """Per-wheel suspension stiffness array."""
        return np.array([s.k_s for s in self.suspensions], dtype=float)

    @functools.cached_property
    def c_s(self) -> np.ndarray:
        """Per-wheel suspension damping array."""
        return np.array([s.c_s for s in self.suspensions], dtype=float)

    @functools.cached_property
    def delta_0(self) -> np.ndarray:
        """Per-wheel free suspension length array."""
        return np.array([s.delta_0 for s in self.suspensions], dtype=float)

    @functools.cached_property
    def m_u(self) -> np.ndarray:
        """Per-wheel unsprung mass array."""
        return np.array([s.m_u for s in self.suspensions], dtype=float)

    @functools.cached_property
    def radii(self) -> np.ndarray:
        """Per-wheel tire radius array (m)."""
        return np.array([t.radius_m for t in self.tires], dtype=float)

    @functools.cached_property
    def widths(self) -> np.ndarray:
        """Per-wheel tire width array (m)."""
        return np.array([t.width_m for t in self.tires], dtype=float)

    @functools.cached_property
    def wheel_inertias(self) -> np.ndarray:
        """Per-wheel rotational inertia array (kg*m^2)."""
        return np.array([t.wheel_inertia for t in self.tires], dtype=float)

    @functools.cached_property
    def sigma_l(self) -> np.ndarray:
        """Per-wheel tire relaxation length array (m)."""
        return np.array([t.sigma_l for t in self.tires], dtype=float)

    @functools.cached_property
    def v_eps(self) -> np.ndarray:
        """Per-wheel tire slip regularization velocity array (m/s)."""
        return np.array([t.v_eps for t in self.tires], dtype=float)

    def wheel_hub_kinematics(
        self,
        p: np.ndarray,
        R_wb: np.ndarray,
        delta_s: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Compute body-frame hub offsets B_w (4, 3) and world-frame hub positions W_w (4, 3)."""
        strut_offset = np.zeros((NUM_WHEELS, 3), dtype=float)
        strut_offset[:, 2] = delta_s - self.delta_0
        w_b = self.mount_offsets + strut_offset
        w_w = p[None, :] + (w_b @ R_wb.T)
        return w_b, w_w

    def ackermann_angles_and_rates(
        self,
        delta: float,
        delta_dot: float,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Map effective front steer (delta, delta_dot) -> per-wheel (delta_w, delta_w_dot)."""
        L = self.wheelbase
        half_tf = 0.5 * self.t_f
        tan_d = np.tan(delta)
        sec2_d = 1.0 + tan_d * tan_d

        denom_fl = L - half_tf * tan_d
        denom_fr = L + half_tf * tan_d
        delta_fl = np.arctan2(L * tan_d, denom_fl)
        delta_fr = np.arctan2(L * tan_d, denom_fr)

        dfl_dd = (L * L * sec2_d) / (denom_fl * denom_fl + (L * tan_d) ** 2)
        dfr_dd = (L * L * sec2_d) / (denom_fr * denom_fr + (L * tan_d) ** 2)

        delta_w = np.array([delta_fl, delta_fr, 0.0, 0.0], dtype=float)
        delta_w_dot = np.array([dfl_dd * delta_dot, dfr_dd * delta_dot, 0.0, 0.0], dtype=float)
        return delta_w, delta_w_dot

    @functools.cached_property
    def _contact_grid(self) -> tuple[np.ndarray, np.ndarray]:
        sampler = self.tire_sampler
        thetas = np.linspace(-sampler.theta_max_rad, sampler.theta_max_rad, sampler.n_theta)
        d_theta = (2.0 * sampler.theta_max_rad) / max(sampler.n_theta, 1)

        c_list = []
        w_list = []
        for tire in self.tires:
            ys = np.linspace(-0.5 * tire.width_m, 0.5 * tire.width_m, sampler.n_y)
            d_y = tire.width_m / max(sampler.n_y, 1)
            th_grid, y_grid = np.meshgrid(thetas, ys, indexing="ij")
            pts = np.stack(
                (
                    tire.radius_m * np.sin(th_grid),
                    y_grid,
                    -tire.radius_m * np.cos(th_grid),
                ),
                axis=-1,
            ).reshape(-1, 3)
            weights = np.full(pts.shape[0], tire.radius_m * d_theta * d_y, dtype=float)
            c_list.append(pts)
            w_list.append(weights)
        return np.stack(c_list, axis=0), np.stack(w_list, axis=0)

    def undeformed_contact_points(self) -> tuple[np.ndarray, np.ndarray]:
        """Return tire-frame candidate points (4, M, 3) and area weights (4, M)."""
        return self._contact_grid

    def sample_contact_patches(  # noqa: PLR0913
        self,
        p: np.ndarray,
        v: np.ndarray,
        omega: np.ndarray,
        R_wb: np.ndarray,
        w_b: np.ndarray,
        w_w: np.ndarray,
        delta_s_dot: np.ndarray,
        delta_w: np.ndarray,
        delta_w_dot: np.ndarray,
        surface: TerramechanicSurface,
    ) -> dict[str, np.ndarray]:
        """Evaluate multipoint softplus contact forces and centers of pressure for all 4 wheels."""
        sampler = self.tire_sampler
        radii = self.radii
        c_local, weights = self.undeformed_contact_points()
        R_bt = Rotation.from_euler("z", delta_w).as_matrix()

        c_rel_b = np.einsum("nij,nmj->nmi", R_bt, c_local)
        c_b = w_b[:, None, :] + c_rel_b
        c_w = p[None, None, :] + np.einsum("ij,nmj->nmi", R_wb, c_b)

        e_s_b = np.array([0.0, 0.0, 1.0], dtype=float)
        e_z = np.array([0.0, 0.0, 1.0], dtype=float)
        steer_vel_b = np.cross(delta_w_dot[:, None, None] * e_z[None, None, :], c_rel_b)
        v_c_b = (
            v[None, None, :]
            + np.cross(omega[None, None, :], c_b)
            + delta_s_dot[:, None, None] * e_s_b[None, None, :]
            + steer_vel_b
        )
        v_c_w = np.einsum("ij,nmj->nmi", R_wb, v_c_b)

        z_g, n_g = surface.height_and_normal(c_w[..., :2])

        radial = w_w[:, None, :] - c_w
        n_w = radial / np.maximum(np.linalg.norm(radial, axis=-1, keepdims=True), 1e-9)

        xi_raw = n_g[..., 2] * (z_g - c_w[..., 2])
        xi_dot_raw = -np.sum(n_g * v_c_w, axis=-1)

        beta = np.log(2.0) / (sampler.eps_r * radii)[:, None]
        sp = np.logaddexp(0.0, beta * xi_raw)
        sig = expit(beta * xi_raw)
        xi = sp / beta
        xi_dot = sig * xi_dot_raw

        p_n = surface.normal_stress(xi, xi_dot, c_w[..., :2])
        f_n_pts = weights * p_n
        f_n_sum = np.sum(f_n_pts, axis=-1)
        F_n_w = np.sum(f_n_pts[..., None] * n_w, axis=1)

        c0_b = w_b.copy()
        c0_b[:, 2] -= radii
        c0_w = p[None, :] + (c0_b @ R_wb.T)

        denom = f_n_sum + sampler.eps_c
        c_bar_w = (np.sum(f_n_pts[..., None] * c_w, axis=1) + sampler.eps_c * c0_w) / denom[:, None]
        xi_bar = np.sum(f_n_pts * xi, axis=-1) / denom

        return {
            "F_n_w": F_n_w,
            "f_n_sum": f_n_sum,
            "c_bar_w": c_bar_w,
            "xi_bar": xi_bar,
        }

    def contact_patch_slips(  # noqa: PLR0913
        self,
        p: np.ndarray,
        v: np.ndarray,
        omega: np.ndarray,
        omega_w: np.ndarray,
        R_wb: np.ndarray,
        w_b: np.ndarray,
        delta_s_dot: np.ndarray,
        delta_w: np.ndarray,
        delta_w_dot: np.ndarray,
        c_bar_w: np.ndarray,
        xi_bar: np.ndarray,
    ) -> dict[str, np.ndarray]:
        """Compute body-frame contact lever arm, tire-frame velocity, and kinematic slips."""
        R_bw = R_wb.T
        R_bt = Rotation.from_euler("z", delta_w).as_matrix()
        R_tb = np.swapaxes(R_bt, 1, 2)

        c_bar_b = (c_bar_w - p[None, :]) @ R_bw.T
        lever_from_hub_b = c_bar_b - w_b

        e_s_b = np.array([0.0, 0.0, 1.0], dtype=float)
        e_z = np.array([0.0, 0.0, 1.0], dtype=float)
        steer_vel_b = np.cross(delta_w_dot[:, None] * e_z[None, :], lever_from_hub_b)
        v_cbar_b = (
            v[None, :]
            + np.cross(omega[None, :], c_bar_b)
            + delta_s_dot[:, None] * e_s_b[None, :]
            + steer_vel_b
        )

        v_cbar_t = np.einsum("nij,nj->ni", R_tb, v_cbar_b)
        v_wx, v_wy = v_cbar_t[:, 0], v_cbar_t[:, 1]

        v_eps = self.v_eps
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


def quat_derivative(q: np.ndarray, omega: np.ndarray) -> np.ndarray:
    """Scalar-first quaternion derivative dq/dt = 0.5 * q * [0, omega]."""
    qw, qx, qy, qz = q
    wx, wy, wz = omega
    return 0.5 * np.array(
        [
            -qx * wx - qy * wy - qz * wz,
            qw * wx + qy * wz - qz * wy,
            qw * wy - qx * wz + qz * wx,
            qw * wz + qx * wy - qy * wx,
        ],
        dtype=float,
    )


def rover_dynamics(  # noqa: PLR0915
    x: np.ndarray,
    u_cmd: np.ndarray,
    surface: TerramechanicSurface,
    chassis: ChassisParams,
    return_aux: bool = False,
) -> np.ndarray | tuple[np.ndarray, dict[str, np.ndarray]]:
    """Evaluate continuous-time state derivative dx/dt = f(x, u_cmd) for the 35-state rover."""
    p = x[IP]
    q = Rotation.from_quat(x[IQ], scalar_first=True).as_quat(scalar_first=True)
    v = x[IV]
    omega = x[IOMEGA]
    omega_w = x[IOMEGA_W]
    kappa_hat = x[IKAPPA]
    alpha_hat = x[IALPHA]
    delta_s = x[IDELTA_S]
    delta_s_dot = x[IDELTA_S_DOT]
    delta = float(x[IDELTA])
    u_eff = float(x[IU])

    st, dt_p = chassis.steering, chassis.drivetrain
    delta_cmd = float(np.clip(u_cmd[0], st.delta_min_rad, st.delta_max_rad))
    u_throt_cmd = float(np.clip(u_cmd[1], -dt_p.u_max, dt_p.u_max))
    delta_dot = (st.gain * delta_cmd - delta) / st.tau_s
    u_dot = (dt_p.gain * u_throt_cmd - u_eff) / dt_p.tau_s

    rot_wb = Rotation.from_quat(q, scalar_first=True)
    R_wb = rot_wb.as_matrix()
    R_bw = R_wb.T

    delta_w, delta_w_dot = chassis.ackermann_angles_and_rates(delta, delta_dot)
    w_b, w_w = chassis.wheel_hub_kinematics(p, R_wb, delta_s)

    patch = chassis.sample_contact_patches(
        p, v, omega, R_wb, w_b, w_w, delta_s_dot, delta_w, delta_w_dot, surface
    )
    slips = chassis.contact_patch_slips(
        p,
        v,
        omega,
        omega_w,
        R_wb,
        w_b,
        delta_s_dot,
        delta_w,
        delta_w_dot,
        patch["c_bar_w"],
        patch["xi_bar"],
    )

    g_w = np.array([0.0, 0.0, -chassis.gravity], dtype=float)
    g_b = R_bw @ g_w
    F_n_b = patch["F_n_w"] @ R_bw.T
    F_n_s = F_n_b[:, 2]
    F_s = chassis.k_s * delta_s + chassis.c_s * delta_s_dot
    delta_s_ddot = (F_n_s - F_s) / chassis.m_u + g_b[2]

    fz_contact = np.linalg.norm(patch["F_n_w"], axis=-1)
    F_wx, F_wy = surface.tire_forces(kappa_hat, alpha_hat, fz_contact, patch["c_bar_w"][:, :2])

    relax_rate = np.maximum(np.abs(slips["v_wx"]), chassis.v_eps) / chassis.sigma_l
    kappa_hat_dot = relax_rate * (slips["kappa"] - kappa_hat)
    alpha_hat_dot = relax_rate * (slips["alpha"] - alpha_hat)

    split = np.asarray(dt_p.torque_split, dtype=float)
    T_drive = split * np.clip(dt_p.k_torque * u_eff - dt_p.b_emf * omega_w, -dt_p.t_max, dt_p.t_max)
    omega_w_dot = (T_drive - slips["r_w"] * F_wx) / chassis.wheel_inertias

    R_bt = Rotation.from_euler("z", delta_w).as_matrix()
    f_w_t = np.stack((F_wx, F_wy, F_s), axis=-1)
    f_w_b = np.einsum("nij,nj->ni", R_bt, f_w_t)

    speed = np.linalg.norm(v)
    F_ext_b = -chassis.drag_coeff * speed * v
    F_veh_b = np.sum(f_w_b, axis=0) + F_ext_b
    M_veh_b = np.sum(np.cross(slips["c_bar_b"], f_w_b), axis=0)

    # The hubs move with the chassis in x and y, but ride on their own strut state in z.
    mass_b = np.array([chassis.mass_kg, chassis.mass_kg, chassis.sprung_mass_kg], dtype=float)
    v_dot = (F_veh_b / mass_b) + g_b - np.cross(omega, v)
    J = chassis.inertia_matrix
    omega_dot = chassis.inertia_inv @ (M_veh_b - np.cross(omega, J @ omega))
    p_dot = R_wb @ v
    q_dot = quat_derivative(q, omega)

    dx = np.empty(NX, dtype=float)
    dx[IP] = p_dot
    dx[IQ] = q_dot
    dx[IV] = v_dot
    dx[IOMEGA] = omega_dot
    dx[IOMEGA_W] = omega_w_dot
    dx[IKAPPA] = kappa_hat_dot
    dx[IALPHA] = alpha_hat_dot
    dx[IDELTA_S] = delta_s_dot
    dx[IDELTA_S_DOT] = delta_s_ddot
    dx[IDELTA] = delta_dot
    dx[IU] = u_dot

    if not return_aux:
        return dx

    aux = {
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
    return dx, aux


def rover_step_rk4(
    x: np.ndarray,
    u_cmd: np.ndarray,
    dt: float,
    surface: TerramechanicSurface,
    chassis: ChassisParams,
    n_sub: int = 10,
) -> np.ndarray:
    """Fixed-step RK4 integrator with substepping for stiff contact/suspension dynamics."""
    h = dt / n_sub
    xk = x.copy()
    for _ in range(n_sub):
        k1 = rover_dynamics(xk, u_cmd, surface, chassis)
        k2 = rover_dynamics(xk + 0.5 * h * k1, u_cmd, surface, chassis)
        k3 = rover_dynamics(xk + 0.5 * h * k2, u_cmd, surface, chassis)
        k4 = rover_dynamics(xk + h * k3, u_cmd, surface, chassis)
        xk = xk + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
        xk[IQ] = Rotation.from_quat(xk[IQ], scalar_first=True).as_quat(scalar_first=True)
    return xk


class TerrainRover:
    """Stateful wrapper around the 35-DOF rover_dynamics and an injected TerramechanicSurface."""

    def __init__(
        self,
        chassis: ChassisParams | None = None,
        surface: TerramechanicSurface = FLAT_SURFACE,
        x0: np.ndarray | None = None,
        dt: float = 0.02,
        n_sub: int = 10,
        kturn_params: object = None,
    ) -> None:
        """Initialize the rover simulator state and integration settings."""
        self.chassis = chassis or ChassisParams.from_robot(DEFAULT_ROVER_MODEL)
        self.surface = surface
        self.dt = dt
        self.n_sub = n_sub
        self.params = kturn_params
        self.state = self.at_rest() if x0 is None else np.asarray(x0, dtype=float).copy()

    def at_rest(
        self,
        x: float = 0.0,
        y: float = 0.0,
        yaw: float = 0.0,
        settle_s: float = 0.25,
    ) -> np.ndarray:
        """Initialize the 35-state vector in static equilibrium on ``self.surface``."""
        s = np.zeros(NX, dtype=float)
        z_g, _ = self.surface.height_and_normal(np.array([x, y], dtype=float))

        c = self.chassis
        fz_f = 0.5 * c.sprung_mass_kg * c.gravity * (c.l_r / c.wheelbase)
        fz_r = 0.5 * c.sprung_mass_kg * c.gravity * (c.l_f / c.wheelbase)
        fz_static = np.array([fz_f, fz_f, fz_r, fz_r], dtype=float)
        delta_s0 = fz_static / c.k_s

        z_cog = float(z_g) + float(np.mean(c.radii + c.delta_0 - delta_s0 - c.mount_offsets[:, 2]))
        s[IP] = [x, y, z_cog]
        s[IQ] = Rotation.from_euler("z", yaw).as_quat(scalar_first=True)
        s[IDELTA_S] = delta_s0

        u_zero = np.zeros(2, dtype=float)
        for _ in range(round(settle_s / self.dt)):
            s = rover_step_rk4(s, u_zero, self.dt, self.surface, c, n_sub=self.n_sub)
        s[IV] = 0.0
        s[IOMEGA] = 0.0
        s[IOMEGA_W] = 0.0
        return s

    def step(self, steer_stick: float, throttle_stick: float) -> np.ndarray:
        """Map normalized sticks [-1, 1] -> [delta_cmd_rad, u_cmd] and advance by dt."""
        delta_cmd = float(steer_stick) * self.chassis.steering.delta_max_rad
        u_cmd = np.array([delta_cmd, float(throttle_stick)], dtype=float)
        self.state = rover_step_rk4(
            self.state, u_cmd, self.dt, self.surface, self.chassis, n_sub=self.n_sub
        )
        return self.state
