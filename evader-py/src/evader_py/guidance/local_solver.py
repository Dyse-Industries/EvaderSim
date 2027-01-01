"""Local iLQR: box-constrained tracking of a reference through a ``ControlModel``.

The derivation is in ``analysis/notebooks/05_ilqr_controller.ipynb``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Protocol

import numpy as np

from evader_py.guidance.plan import IlqrConfig
from evader_py.guidance.planning_model import PSTEER, PV, PX, PY, PYAW, RoverPlanningModel
from evader_py.terrain import TerramechanicParams
from evader_py.vehicles.terrain_rover import ChassisParams

SUBSTEP_S = 0.025  # integration step, short enough for the steering lag


class ControlModel(Protocol):
    """Everything ``IlqrSolver`` may ask of a vehicle."""

    nx: int
    nu: int
    stick_min: np.ndarray
    stick_max: np.ndarray

    def dynamics(self, x: np.ndarray, u: np.ndarray) -> np.ndarray:
        """Return ``dx/dt = f(x, u)``, shape ``(nx,)``."""
        ...

    def jacobian(self, x: np.ndarray, u: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return ``(df/dx, df/du)``."""
        ...


class RoverControlModel(RoverPlanningModel):
    """The planner's five-state rover with acceleration held inside tire grip."""

    def __init__(
        self, chassis: ChassisParams, ground: TerramechanicParams, grip_fraction: float
    ) -> None:
        """Add the stick limits."""
        super().__init__(chassis, ground, grip_fraction)
        throttle = chassis.drivetrain.u_max
        self.stick_min, self.stick_max = np.array([-1.0, -throttle]), np.array([1.0, throttle])

    def _over_grip(self, v: float, steer: float, a: float) -> float | None:
        """Return the grip limit when ``a`` is past it, else ``None``."""
        rho = math.tan(steer) / (self.L * (1 + self._eps(v)))
        sign = math.copysign(1.0, a)
        _, Fyr, G = self._axle_loads(v, rho)
        shift, R = self.m * self.h / self.L, self._resist(v, rho) + sign * G
        qa = self.mf**2 - (self.grip * shift) ** 2
        qb = self.mf * R - self.grip**2 * self.Nr * shift
        qc = R * R + Fyr * Fyr - (self.grip * self.Nr) ** 2
        limit = (-qb + sign * math.sqrt(max(0.0, qb * qb - qa * qc))) / qa
        return limit if sign * a > sign * limit else None

    def dynamics(self, x: np.ndarray, u: np.ndarray) -> np.ndarray:
        """Planning dynamics with ``dv/dt`` clipped at the grip limit."""
        dx = super().dynamics(x, u)
        limit = self._over_grip(float(x[PV]), float(x[PSTEER]), float(dx[PV]))
        if limit is not None:
            dx[PV] = limit
        return dx

    def jacobian(self, x: np.ndarray, u: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Planning Jacobians. Past the limit, neither the throttle nor the state changes ``dv/dt``."""
        A, B = super().jacobian(x, u)
        if (
            self._over_grip(float(x[PV]), float(x[PSTEER]), float(super().dynamics(x, u)[PV]))
            is not None
        ):
            A[PV], B[PV] = 0.0, 0.0
        return A, B


@dataclass(frozen=True)
class LocalPlan:
    """Solved horizon: states ``(H+1, nx)``, sticks ``(H, nu)``, gains ``(H, nu, nx)``."""

    dt: float
    states: np.ndarray
    controls: np.ndarray
    gains: np.ndarray
    cost: float
    iterations: int


def step_model(model: ControlModel, x: np.ndarray, u: np.ndarray, dt: float) -> np.ndarray:
    """RK4 with substeps short enough for the steering lag."""
    n = max(1, math.ceil(dt / SUBSTEP_S))
    h = dt / n
    for _ in range(n):
        k1 = model.dynamics(x, u)
        k2 = model.dynamics(x + 0.5 * h * k1, u)
        k3 = model.dynamics(x + 0.5 * h * k2, u)
        k4 = model.dynamics(x + h * k3, u)
        x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return x


def linearize_step(
    model: ControlModel, x: np.ndarray, u: np.ndarray, dt: float
) -> tuple[np.ndarray, np.ndarray]:
    """Derivatives ``(F, G)`` of ``step_model``, carried through every RK4 stage."""
    nx = model.nx
    n = max(1, math.ceil(dt / SUBSTEP_S))
    h = dt / n
    D = np.eye(nx, nx + model.nu)  # d x / d (x0, u)

    def stage(x_i: np.ndarray, D_i: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        A, B = model.jacobian(x_i, u)
        slope = A @ D_i
        slope[:, nx:] += B
        return model.dynamics(x_i, u), slope

    for _ in range(n):
        k1, d1 = stage(x, D)
        k2, d2 = stage(x + 0.5 * h * k1, D + 0.5 * h * d1)
        k3, d3 = stage(x + 0.5 * h * k2, D + 0.5 * h * d2)
        k4, d4 = stage(x + h * k3, D + h * d3)
        x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        D = D + h / 6 * (d1 + 2 * d2 + 2 * d3 + d4)
    return D[:, :nx], D[:, nx:]


def solve_box_qp(
    H: np.ndarray, g: np.ndarray, lo: np.ndarray, hi: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Exact two-input ``min 0.5 k'Hk + g'k`` in a box. Returns ``k`` and which inputs are free."""
    k = -np.linalg.solve(H, g)
    if np.all((lo <= k) & (k <= hi)):
        return k, np.array([True, True])
    # Otherwise the minimum is on an edge: fix one input at a bound and solve for the other.
    edges = []
    for i, j in ((0, 1), (1, 0)):
        for bound in (lo[i], hi[i]):
            k = np.empty(2)
            k[i] = bound
            k[j] = min(hi[j], max(lo[j], -(g[j] + H[j, i] * bound) / H[j, j]))
            edges.append((0.5 * k @ H @ k + g @ k, k))
    k = min(edges, key=lambda e: e[0])[1]
    return k, (lo < k) & (k < hi)


class IlqrSolver:
    """Box-constrained iLQR that tracks a reference through a ``ControlModel``."""

    def __init__(self, model: ControlModel, config: IlqrConfig) -> None:
        """Keep the process model and the cost weights."""
        self.model = model
        self.cfg = config
        self._Ru = np.diag([config.track_r_steer, config.track_r_throttle])
        self._stage_q = (config.track_q_pos, config.track_q_yaw, config.track_q_v)
        self._term_q = (config.track_q_term_pos, config.track_q_term_yaw, config.track_q_term_v)

    def solve(
        self, x0: np.ndarray, ref_x: np.ndarray, ref_u: np.ndarray, u_init: np.ndarray | None = None
    ) -> LocalPlan:
        """Track ``ref_x`` ``(H+1, nx)`` and ``ref_u`` ``(H, nu)`` from ``x0``."""
        xs, us = self._rollout(x0, ref_u if u_init is None else u_init)
        cost = self._cost(xs, us, ref_x, ref_u)
        reg, iterations = 1e-3, 0
        while iterations < self.cfg.local_max_iterations:
            iterations += 1
            k_ff, K, predicted = self._backward(xs, us, ref_x, ref_u, reg)
            if np.abs(k_ff).max() < 1e-5:
                break
            for alpha in (1.0, 0.5, 0.25, 0.1, 0.05):
                new_xs, new_us = self._rollout(x0, us + alpha * k_ff, xs, K)
                new_cost = self._cost(new_xs, new_us, ref_x, ref_u)
                expected = -(alpha * predicted[0] + alpha**2 * predicted[1])
                if cost - new_cost > 0.0 and cost - new_cost >= 1e-4 * expected:
                    break
            else:
                reg *= 5.0
                continue
            gained, xs, us, cost = cost - new_cost, new_xs, new_us, new_cost
            reg = max(reg / 5.0, 1e-6)
            if gained < 1e-4:
                break
        gains = self._backward(xs, us, ref_x, ref_u, 1e-6)[1]
        return LocalPlan(self.cfg.dt, xs, us, gains, cost, iterations)

    def _rollout(
        self,
        x0: np.ndarray,
        us: np.ndarray,
        around: np.ndarray | None = None,
        K: np.ndarray | None = None,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Simulate ``us``, with feedback ``-K (x - around)`` when given."""
        xs = np.empty((len(us) + 1, self.model.nx))
        out = np.empty_like(us)
        xs[0] = x0
        for k, u in enumerate(us):
            du = 0.0 if around is None else K[k] @ (xs[k] - around[k])
            out[k] = np.clip(u - du, self.model.stick_min, self.model.stick_max)
            xs[k + 1] = step_model(self.model, xs[k], out[k], self.cfg.dt)
        return xs, out

    def _state_cost(
        self, x: np.ndarray, ref: np.ndarray, q: tuple
    ) -> tuple[float, np.ndarray, np.ndarray]:
        """Position, heading and world-frame velocity error, as ``(cost, gradient, Hessian)``."""
        q_pos, q_yaw, q_v = q
        c, s, v = math.cos(x[PYAW]), math.sin(x[PYAW]), float(x[PV])
        err = np.array(
            [
                x[PX] - ref[PX],
                x[PY] - ref[PY],
                math.remainder(x[PYAW] - ref[PYAW], math.tau),
                v * c - ref[PV] * math.cos(ref[PYAW]),
                v * s - ref[PV] * math.sin(ref[PYAW]),
            ]
        )
        J = np.zeros((5, self.model.nx))
        J[0, PX] = J[1, PY] = J[2, PYAW] = 1.0
        J[3, PYAW], J[3, PV], J[4, PYAW], J[4, PV] = -v * s, c, v * c, s
        W = np.array([q_pos, q_pos, q_yaw, q_v, q_v])
        return 0.5 * float(W @ (err * err)), J.T @ (W * err), (J.T * W) @ J

    def _cost(self, xs: np.ndarray, us: np.ndarray, ref_x: np.ndarray, ref_u: np.ndarray) -> float:
        du = us - ref_u
        total = (
            0.5 * float(np.sum((du @ self._Ru) * du))
            + self._state_cost(xs[-1], ref_x[-1], self._term_q)[0]
        )
        return total + sum(
            self._state_cost(x, r, self._stage_q)[0]
            for x, r in zip(xs[:-1], ref_x[:-1], strict=True)
        )

    def _backward(
        self, xs: np.ndarray, us: np.ndarray, ref_x: np.ndarray, ref_u: np.ndarray, reg: float
    ) -> tuple[np.ndarray, np.ndarray, tuple[float, float]]:
        """Riccati pass with stick limits. An input at its limit gets a zero gain row."""
        k_ff, K = np.zeros_like(us), np.zeros((len(us), self.model.nu, self.model.nx))
        linear = quadratic = 0.0
        _, p, P = self._state_cost(xs[-1], ref_x[-1], self._term_q)
        for k in range(len(us) - 1, -1, -1):
            F, G = linearize_step(self.model, xs[k], us[k], self.cfg.dt)
            _, lx, lxx = self._state_cost(xs[k], ref_x[k], self._stage_q)
            qx, qu = lx + F.T @ p, self._Ru @ (us[k] - ref_u[k]) + G.T @ p
            Qxx, Quu, Qux = lxx + F.T @ P @ F, self._Ru + G.T @ P @ G, G.T @ P @ F
            H = Quu + reg * np.eye(self.model.nu)
            k_ff[k], free = solve_box_qp(
                H, qu, self.model.stick_min - us[k], self.model.stick_max - us[k]
            )
            if free.any():
                K[k][free] = np.linalg.solve(H[np.ix_(free, free)], Qux[free])
            linear += float(qu @ k_ff[k])
            quadratic += 0.5 * float(k_ff[k] @ Quu @ k_ff[k])
            p = qx - K[k].T @ (Quu @ k_ff[k] + qu) + Qux.T @ k_ff[k]
            P = Qxx + K[k].T @ Quu @ K[k] - K[k].T @ Qux - Qux.T @ K[k]
            P = 0.5 * (P + P.T)
        return k_ff, K, (linear, quadratic)
