"""Vehicle model interface for ``GlobalPlanner`` and the rover that implements it.

``GlobalPlanner`` sees a vehicle only through ``PlanningModel``. ``RoverPlanningModel``
reduces the 35-state rover to five states. The derivation is in
``analysis/notebooks/04_global_planner.ipynb``.
"""

from __future__ import annotations

import math
from typing import Protocol, Self

import numpy as np
from scipy.optimize import brentq

from evader_py.terrain import TerramechanicParams, load_terrain_params
from evader_py.vehicles.terrain_rover import ChassisParams

STEER_HEADROOM = 0.85  # Reserve 15% steering authority for closed-loop feedback
THROTTLE_HEADROOM = 0.90  # Reserve 10% throttle authority for closed-loop feedback

PX, PY, PYAW, PV, PSTEER = range(5)  # x_P = [x, y, psi, v, delta_e], (x, y) at the COG


class PlanningModel(Protocol):
    """Everything ``GlobalPlanner`` may ask of a vehicle."""

    nx: int
    nu: int
    top_speed_mps: float

    def dynamics(self, x: np.ndarray, u: np.ndarray) -> np.ndarray:
        """Return ``dx/dt = f(x, u)``, shape ``(nx,)``."""
        ...

    def jacobian(self, x: np.ndarray, u: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return ``(df/dx, df/du)``."""
        ...

    def turn_radius(self, v: float) -> float:
        """Smallest planned turning radius at speed ``v`` (m)."""
        ...

    def corner_speed(self, rho: float) -> float:
        """Largest steady speed on curvature ``rho`` (m/s)."""
        ...

    def accel_limits(self, v: float, rho: float) -> tuple[float, float]:
        """Most negative and most positive ``dv/dt`` at ``(v, rho)`` (m/s^2)."""
        ...

    def cusp_time(self, v: float) -> float:
        """Time lost by stopping from ``v`` and returning to it (s)."""
        ...

    def steer_for(self, v: float, rho: float) -> float:
        """Steering angle that holds ``rho`` at ``v`` (rad)."""
        ...

    def steer_delay(self, v: float) -> float:
        """Delay from steering command to yaw rate (s)."""
        ...

    def controls_for(self, v: float, a: float, rho: float) -> np.ndarray:
        """Sticks that hold ``rho`` and accelerate at ``a``."""
        ...

    def cog_offset(self, v: float) -> float:
        """Distance from the path point forward to the COG (m)."""
        ...


class RoverPlanningModel:
    """Five-state rover reduced from ``ChassisParams`` and ``TerramechanicParams``."""

    nx: int = 5
    nu: int = 2

    def __init__(
        self, chassis: ChassisParams, ground: TerramechanicParams, grip_fraction: float
    ) -> None:
        """Solve the static wheel load once and collect the constants of the reduced model."""
        if ground.heightfield_kind != "flat":
            raise ValueError(f"the planning model assumes flat ground, not {ground.name!r}")
        if not 0.0 < grip_fraction <= 1.0:
            raise ValueError("grip_fraction must be in (0, 1]")
        if chassis.drivetrain.torque_split != (0.0, 0.0, 0.5, 0.5):
            raise ValueError("the planning model assumes rear-wheel drive with an even split")
        if chassis.l_f != chassis.l_r or ground.gamma != 1.0:
            raise ValueError("the planning model assumes l_f = l_r and gamma = 1")
        c, g = chassis, ground
        self.m, self.L, self.lf, self.lr, self.tr = c.mass_kg, c.wheelbase, c.l_f, c.l_r, c.t_r
        self.Iz, self.cd, self.sigma = c.inertia_diag[2], c.drag_coeff, float(c.sigma_l[2])
        self.v_eps = float(c.v_eps[2])
        self.mu, self.ck, self.ca, self.C = g.mu, g.c_kappa_bar, g.c_alpha_bar, g.pacejka_C
        self.grip = grip_fraction * g.mu
        self.KT, self.b = c.drivetrain.gain * c.drivetrain.k_torque, c.drivetrain.b_emf
        self.u_max = c.drivetrain.u_max
        self.steer_full, self.tau_s = c.steering.gain * c.steering.delta_max_rad, c.steering.tau_s

        weight = self.m * c.gravity
        self.Nf, self.Nr = weight * self.lr / self.L, weight * self.lf / self.L
        self.ca_weight = self.ca * weight
        self.Lam = self.ca_weight * self.lf * self.lr

        pts, area = (a[2] for a in c.undeformed_contact_points())
        R0 = float(c.radii[2])
        cos_t = -pts[:, 2] / R0
        beta = math.log(2.0) / (c.tire_sampler.eps_r * R0)

        def depth(z: float) -> np.ndarray:
            return np.logaddexp(0.0, beta * (R0 * cos_t - z)) / beta

        z_w = brentq(
            lambda z: float(np.sum(area * g.k_n * depth(z) * cos_t)) - weight / 4,
            0.5 * R0,
            1.2 * R0,
        )
        xi = depth(z_w)
        self.rw = float(np.sum(area * xi * (R0 * cos_t - xi)) / np.sum(area * xi))
        self.h = z_w + c.delta_0[0] - c.sprung_mass_kg * c.gravity / (4 * c.k_s[0]) - c.h_f
        inertia = c.wheel_inertias
        self.mf = self.m + (inertia[0] + inertia[1]) / self.rw**2
        self.Jr = inertia[2] + inertia[3]
        self.damp = self.b / self.rw**2
        self.slip_v = self.damp / (self.ck * self.Nr)  # dS/d|v|
        self.axle_v = self.damp * self.tr**2 / (4 * self.Lam)  # eps * S / |v|
        self.top_speed_mps = self._top_speed()

    @classmethod
    def load(cls, robot: str, terrain: str, grip_fraction: float) -> Self:
        """Build the model from the robot and terrain names given at launch."""
        return cls(ChassisParams.from_robot(robot), load_terrain_params(terrain), grip_fraction)

    # Reduced equations
    def _S(self, v: float) -> float:
        return 1.0 + self.slip_v * abs(v)

    def _eps(self, v: float) -> float:
        return self.axle_v * abs(v) / self._S(v)

    def _resist(self, v: float, rho: float) -> float:
        e = self._eps(v)
        corner = (self.m * v * v * rho) ** 2 / self.ca_weight
        return float(np.sign(v)) * (self.cd * v * v + corner + self.Lam * e * (1 + e) * rho * rho)

    def _motor_accel(self, v: float, rho: float, throttle: float) -> float:
        S = self._S(v)
        drive = self.KT * throttle / self.rw - self.damp * v - S * self._resist(v, rho)
        return drive / (self.mf * S + self.Jr / self.rw**2)

    def _axle_loads(self, v: float, rho: float) -> tuple[float, float, float]:
        """Front and rear cornering force, and the rear grip spent turning the driven axle."""
        M = self.Lam * self._eps(v) * abs(rho)
        sM = M if v >= 0.0 else -M
        corner = self.m * v * v * abs(rho)
        return (corner * self.lr + sM) / self.L, (corner * self.lf - sM) / self.L, 2 * M / self.tr

    def _top_speed(self) -> float:
        def spare(v: float) -> float:
            return THROTTLE_HEADROOM * self.u_max - self.controls_for(v, 0.0, 0.0)[1]

        return float(brentq(spare, 1e-3, self.KT * self.rw / self.b))

    def body_velocity(self, steer: float, throttle: float) -> np.ndarray:
        """Steady body velocity ``[vx, vy, wz]`` at the COG while both sticks are held."""
        curvature = math.tan(self.steer_full * float(np.clip(steer, -1.0, 1.0))) / self.L
        throttle = float(np.clip(throttle, -self.u_max, self.u_max))

        def accel(v: float) -> float:
            return self._motor_accel(v, curvature / (1 + self._eps(v)), throttle)

        free_speed = self.KT * self.u_max * self.rw / self.b
        v = float(brentq(accel, -free_speed, free_speed))
        wz = v * curvature / (1 + self._eps(v))
        return np.array([v, wz * self.cog_offset(v), wz])

    # ``PlanningModel`` interface
    def dynamics(self, x: np.ndarray, u: np.ndarray) -> np.ndarray:
        """Reduced state derivative. The plan keeps within ``accel_limits``, so nothing is clipped."""
        psi, v, steer = float(x[PYAW]), float(x[PV]), float(x[PSTEER])
        rho = math.tan(steer) / (self.L * (1 + self._eps(v)))
        r, w = v * rho, v * rho * self.cog_offset(v)
        cp, sp = math.cos(psi), math.sin(psi)
        steer_rate = (self.steer_full * float(u[0]) - steer) / self.steer_delay(v)
        return np.array(
            [
                v * cp - w * sp,
                v * sp + w * cp,
                r,
                self._motor_accel(v, rho, float(u[1])),
                steer_rate,
            ]
        )

    def jacobian(self, x: np.ndarray, u: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Linearization with the steering delay held at its value."""
        psi, v, steer = float(x[PYAW]), float(x[PV]), float(x[PSTEER])
        s, S, e, t = float(np.sign(v)), self._S(v), self._eps(v), math.tan(steer)
        rho = t / (self.L * (1 + e))
        e_v, S_v = s * self.axle_v / S**2, s * self.slip_v
        rho_v, rho_d = -rho * e_v / (1 + e), (1 + t * t) / (self.L * (1 + e))
        r_v, r_d = rho + v * rho_v, v * rho_d
        d, d_v = self.cog_offset(v), self.lr * e_v - 2 * abs(v) * self.m / self.ca_weight
        w, w_v, w_d = v * rho * d, r_v * d + v * rho * d_v, r_d * d

        k = (self.m * v) ** 2 / self.ca_weight
        R_rho = 2 * s * rho * (k * v * v + self.Lam * e * (1 + e))
        R_v = (
            s * (2 * self.cd * v + 4 * k * v * rho**2 + self.Lam * (1 + 2 * e) * e_v * rho**2)
            + R_rho * rho_v
        )
        D = self.mf * S + self.Jr / self.rw**2
        a = self._motor_accel(v, rho, float(u[1]))
        T = self.steer_delay(v)

        cp, sp = math.cos(psi), math.sin(psi)
        A, B = np.zeros((self.nx, self.nx)), np.zeros((self.nx, self.nu))
        A[PX, PYAW:] = -v * sp - w * cp, cp - w_v * sp, -w_d * sp
        A[PY, PYAW:] = v * cp - w * sp, sp + w_v * cp, w_d * cp
        A[PYAW, PV:] = r_v, r_d
        A[PV, PV:] = (
            -(self.damp + S * R_v + S_v * (self._resist(v, rho) + self.mf * a)) / D,
            -S * R_rho * rho_d / D,
        )
        A[PSTEER, PSTEER] = -1 / T
        B[PV, 1] = self.KT / (self.rw * D)
        B[PSTEER, 0] = self.steer_full / T
        return A, B

    def turn_radius(self, v: float) -> float:
        """Radius at the steering angle left after the feedback reserve."""
        return self.L * (1 + self._eps(v)) / math.tan(STEER_HEADROOM * self.steer_full)

    def corner_speed(self, rho: float) -> float:
        """Largest speed that meets both axle grip limits at constant speed."""

        def spare(v: float) -> float:
            Fyf, Fyr, G = self._axle_loads(v, rho)
            front = self.grip * self.Nf - abs(Fyf)
            return min(front, self.grip * self.Nr - math.hypot(abs(self._resist(v, rho)) + G, Fyr))

        if spare(self.top_speed_mps) >= 0.0:
            return self.top_speed_mps
        return float(brentq(spare, 0.0, self.top_speed_mps))

    def accel_limits(self, v: float, rho: float) -> tuple[float, float]:
        """Tighter of the grip limit and the motor limit in each direction."""
        _, Fyr, G = self._axle_loads(v, rho)
        shift = self.m * self.h / self.L
        out = []
        for sign in (-1.0, 1.0):
            R = self._resist(v, rho) + sign * G
            qa = self.mf**2 - (self.grip * shift) ** 2
            qb = self.mf * R - self.grip**2 * self.Nr * shift
            qc = R * R + Fyr * Fyr - (self.grip * self.Nr) ** 2
            by_grip = (-qb + sign * math.sqrt(max(0.0, qb * qb - qa * qc))) / qa
            by_motor = self._motor_accel(v, rho, sign * THROTTLE_HEADROOM * self.u_max)
            out.append(sign * min(sign * by_grip, sign * by_motor))
        return out[0], out[1]

    def cusp_time(self, v: float) -> float:
        """Mean of the stop and restart times at the standstill limits."""
        back, fwd = self.accel_limits(0.0, 0.0)
        return 0.5 * v * (1 / fwd + 1 / abs(back))

    def steer_for(self, v: float, rho: float) -> float:
        """Invert the steady curvature."""
        return math.atan(self.L * (1 + self._eps(v)) * rho)

    def steer_delay(self, v: float) -> float:
        """Steering lag, yaw inertia and slip relaxation."""
        e = self._eps(v)
        relax = self.sigma * self.axle_v / ((1 + e) * self._S(v) ** 2)
        return self.tau_s + self.Iz * abs(v) / (self.Lam * (1 + e)) + relax

    def controls_for(self, v: float, a: float, rho: float) -> np.ndarray:
        """Steering angle plus the throttle that inverts the rear wheel balance."""
        Fr = self.mf * a + self._resist(v, rho)
        _, Fyr, _ = self._axle_loads(v, rho)
        F = math.hypot(Fr, Fyr)
        used = min(1.0, F / (self.mu * (self.Nr + self.m * self.h * a / self.L)))
        kappa = (
            self.mu * self.C / self.ck * math.tan(math.asin(used) / self.C) * Fr / F
            if F > 0.0
            else 0.0
        )
        if abs(v) < self.v_eps:
            rim = v + kappa * self.v_eps
        else:
            rim = v / (1 - abs(kappa)) if kappa * v > 0.0 else v * (1 - abs(kappa))
        torque = self.b * rim / self.rw + self.rw * Fr + self.Jr * a / self.rw
        u = np.array([self.steer_for(v, rho) / self.steer_full, torque / self.KT])
        return np.clip(u, [-1.0, -self.u_max], [1.0, self.u_max])

    def cog_offset(self, v: float) -> float:
        """Distance ``d(v)``: the rear axle at low speed, closer to the COG as tires slip."""
        return self.lr * (1 + self._eps(v)) - v * abs(v) * self.m / self.ca_weight
