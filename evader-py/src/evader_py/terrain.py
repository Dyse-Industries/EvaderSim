"""Terrain contact query contract and built-in surfaces for rover dynamics and estimation."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Protocol

import numpy as np

from evader_py.estimation.ground import GroundSurface
from evader_py.json_params import JsonParams


@dataclass(frozen=True)
class TerramechParams(JsonParams):
    """Terramechanic surface normal-foundation, sinkage, and Pacejka traction parameters."""

    k_n: float = 1.8e6  # elastic-foundation normal stiffness (N/m^3)
    c_n: float = 4.5e4  # elastic-foundation normal damping (N*s/m^3)
    mu: float = 0.85  # tire-ground friction coefficient (-)
    c_kappa_bar: float = 12.0  # normalized longitudinal stiffness C_kappa / F_z (-)
    c_alpha_bar: float = 10.0  # normalized cornering stiffness C_alpha / F_z (rad^-1)
    pacejka_c: float = 1.5  # Magic Formula shape factor C (with B = 1/C)
    pacejka_e: float = 0.0  # Magic Formula curvature factor E
    gamma: float = 1.0  # load-sensitivity exponent (1.0 = linear baseline)
    fz0: float = 11.0  # nominal static wheel load (N) for sublinear mode
    rolling_res_coeff: float = 0.015  # baseline rolling / compaction resistance fraction (-)
    sinkage_compliance_m_per_n: float = 0.0  # optional soft-soil sinkage slope dz/dFz (m/N)
    slip_eps: float = 1e-6  # small-slip guard for Phi(sigma)/sigma


@dataclass
class SurfaceQueryResult:
    """Output of a high-rate wheel-terrain contact query.

    Supports both scalar single-point queries (shape ``()`` for scalars, ``(2,)`` for ``grad``,
    ``(3,)`` for ``normal``) and batched queries over ``xy`` of shape ``(..., 2)`` (fields carry
    leading shape ``(...)``, ``grad`` has ``(..., 2)``, and ``normal`` has ``(..., 3)``).
    """

    # Geometry
    h: float | np.ndarray = 0.0
    grad: np.ndarray = field(default_factory=lambda: np.zeros(2, dtype=float))
    normal: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 1.0], dtype=float))
    # Terramechanics & derived contact outputs
    params: TerramechParams = field(default_factory=TerramechParams)
    sinkage_z: float | np.ndarray = 0.0  # predicted sinkage [m]
    z_effective: float | np.ndarray = 0.0  # h - sinkage_z (effective road input z_r) [m]
    k_soil_eff: float | np.ndarray = 1e6  # linearized local vertical soil stiffness [N/m]
    k_series_eff: float | np.ndarray = 1e5  # series tire-soil stiffness [N/m]
    thrust_n: float | np.ndarray = 0.0  # tractive effort F_x [N]
    compaction_res_n: float | np.ndarray = 0.0  # compaction resistance R_c [N]
    drawbar_pull_n: float | np.ndarray = 0.0  # F_x - R_c [N]
    # Semantic & belief metadata
    class_id: int | np.ndarray = -1
    confidence: float | np.ndarray = 0.0


def upward_normal_from_grad(grad_xy: np.ndarray) -> np.ndarray:
    """Compute upward unit normal ``(..., 3)`` from horizontal gradient ``(..., 2)``."""
    g = np.asarray(grad_xy, dtype=float)
    gx, gy = g[..., 0], g[..., 1]
    inv_norm = 1.0 / np.sqrt(1.0 + gx * gx + gy * gy)
    return np.stack((-gx * inv_norm, -gy * inv_norm, inv_norm), axis=-1)


def evaluate_pacejka_forces(
    kappa_hat: np.ndarray,
    alpha_hat: np.ndarray,
    fz: np.ndarray,
    params: TerramechParams,
    *,
    c_kappa_scale: np.ndarray | float = 1.0,
    c_alpha_scale: np.ndarray | float = 1.0,
    fz0_override: np.ndarray | float | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Combined-slip normal-scaled Pacejka tire forces ``(F_x, F_y)`` with ``B = 1 / C``."""
    fz_pos = np.maximum(np.asarray(fz, dtype=float), 0.0)
    mu = float(params.mu)
    ck_bar = float(params.c_kappa_bar) * np.asarray(c_kappa_scale, dtype=float)
    ca_bar = float(params.c_alpha_bar) * np.asarray(c_alpha_scale, dtype=float)

    if params.gamma == 1.0:
        sigma_x = (ck_bar * kappa_hat) / mu
        sigma_y = (ca_bar * np.tan(alpha_hat)) / mu
    else:
        fz0 = np.asarray(params.fz0 if fz0_override is None else fz0_override, dtype=float)
        mu_fz = np.maximum(mu * fz_pos, 1e-9)
        scale = np.power(np.maximum(fz_pos / np.maximum(fz0, 1e-6), 1e-9), params.gamma)
        sigma_x = (ck_bar * fz0 * scale * kappa_hat) / mu_fz
        sigma_y = (ca_bar * fz0 * scale * np.tan(alpha_hat)) / mu_fz

    sigma2 = sigma_x * sigma_x + sigma_y * sigma_y
    small = sigma2 < (params.slip_eps * params.slip_eps)
    sigma_safe = np.sqrt(np.where(small, 1.0, sigma2))
    c_shape = float(params.pacejka_c)
    b_sig = sigma_safe / c_shape
    phi = np.sin(c_shape * np.arctan(b_sig - params.pacejka_e * (b_sig - np.arctan(b_sig))))
    ratio = np.where(small, 1.0, phi / sigma_safe)

    scale_f = mu * fz_pos * ratio
    return scale_f * sigma_x, scale_f * sigma_y


class TerrainSurface(Protocol):
    """Protocol for high-rate wheel-terrain contact queries."""

    def query(
        self,
        xy: np.ndarray,
        *,
        fz_n: np.ndarray | float | None = None,
        kappa: np.ndarray | float | None = None,
        alpha: np.ndarray | float | None = None,
        k_tire_n_per_m: np.ndarray | float = 1.2e5,
    ) -> SurfaceQueryResult:
        """Query geometry and terramechanics at world XY coordinates ``(..., 2)`` or ``(2,)``."""
        ...


@dataclass(frozen=True)
class _TerramechQueryOpts:
    fz_n: np.ndarray | float | None = None
    kappa: np.ndarray | float | None = None
    alpha: np.ndarray | float | None = None
    k_tire_n_per_m: np.ndarray | float = 1.2e5
    k_soil_eff: float = 1.0e6
    class_id: int = 0
    confidence: np.ndarray | float = 1.0


def _populate_terramech_query(
    h: np.ndarray | float,
    grad: np.ndarray,
    params: TerramechParams,
    opts: _TerramechQueryOpts,
) -> SurfaceQueryResult:
    """Populate a consistent ``SurfaceQueryResult`` from elevation, gradient, and optional load."""
    is_scalar = np.ndim(h) == 0
    normal = upward_normal_from_grad(grad)
    fz_arr = (
        np.zeros_like(h, dtype=float)
        if opts.fz_n is None
        else np.maximum(np.asarray(opts.fz_n, dtype=float), 0.0)
    )
    sinkage = params.sinkage_compliance_m_per_n * fz_arr
    z_eff = np.asarray(h, dtype=float) - sinkage

    k_soil = np.full_like(z_eff, float(opts.k_soil_eff), dtype=float)
    k_tire = np.asarray(opts.k_tire_n_per_m, dtype=float)
    k_ser = (k_soil * k_tire) / np.maximum(k_soil + k_tire, 1e-9)

    comp_res = params.rolling_res_coeff * fz_arr
    if opts.kappa is not None:
        kap = np.asarray(opts.kappa, dtype=float)
        alp = np.zeros_like(kap) if opts.alpha is None else np.asarray(opts.alpha, dtype=float)
        thrust, _ = evaluate_pacejka_forces(kap, alp, fz_arr, params)
    else:
        thrust = np.zeros_like(z_eff)
    drawbar = thrust - comp_res

    if is_scalar:
        return SurfaceQueryResult(
            h=float(h),
            grad=np.asarray(grad, dtype=float).reshape(2),
            normal=normal.reshape(3),
            params=params,
            sinkage_z=float(sinkage),
            z_effective=float(z_eff),
            k_soil_eff=float(k_soil),
            k_series_eff=float(k_ser),
            thrust_n=float(thrust),
            compaction_res_n=float(comp_res),
            drawbar_pull_n=float(drawbar),
            class_id=int(opts.class_id),
            confidence=float(opts.confidence),
        )
    conf_arr = np.broadcast_to(np.asarray(opts.confidence, dtype=float), z_eff.shape).copy()
    cls_arr = np.full(z_eff.shape, int(opts.class_id), dtype=int)
    return SurfaceQueryResult(
        h=np.asarray(h, dtype=float),
        grad=grad,
        normal=normal,
        params=params,
        sinkage_z=sinkage,
        z_effective=z_eff,
        k_soil_eff=k_soil,
        k_series_eff=k_ser,
        thrust_n=thrust,
        compaction_res_n=comp_res,
        drawbar_pull_n=drawbar,
        class_id=cls_arr,
        confidence=conf_arr,
    )


@dataclass(frozen=True)
class FlatTerrainSurface:
    """Flat horizontal terrain at elevation ``z0`` with uniform ``TerramechParams``."""

    z0: float = 0.0
    params: TerramechParams = field(default_factory=TerramechParams)
    k_soil_eff: float = 1.0e6
    class_id: int = 0
    confidence: float = 1.0

    def query(
        self,
        xy: np.ndarray,
        *,
        fz_n: np.ndarray | float | None = None,
        kappa: np.ndarray | float | None = None,
        alpha: np.ndarray | float | None = None,
        k_tire_n_per_m: np.ndarray | float = 1.2e5,
    ) -> SurfaceQueryResult:
        """Evaluate flat terrain at ``xy`` of shape ``(2,)`` or ``(..., 2)``."""
        pts = np.asarray(xy, dtype=float)
        opts = _TerramechQueryOpts(
            fz_n, kappa, alpha, k_tire_n_per_m, self.k_soil_eff, self.class_id, self.confidence
        )
        if pts.ndim == 1:
            return _populate_terramech_query(
                float(self.z0), np.zeros(2, dtype=float), self.params, opts
            )
        lead = pts.shape[:-1]
        h = np.full(lead, float(self.z0), dtype=float)
        grad = np.zeros((*lead, 2), dtype=float)
        return _populate_terramech_query(h, grad, self.params, opts)


@dataclass(frozen=True)
class AnalyticalTerrainSurface:
    """Callable heightfield ``z = height_fn(x, y)`` with central-difference or analytical gradient."""

    height_fn: Callable[[np.ndarray, np.ndarray], np.ndarray] = lambda x, _y: np.zeros_like(x)
    grad_fn: Callable[[np.ndarray, np.ndarray], tuple[np.ndarray, np.ndarray]] | None = None
    params: TerramechParams = field(default_factory=TerramechParams)
    grad_eps: float = 1e-4
    k_soil_eff: float = 1.0e6
    class_id: int = 0
    confidence: float = 1.0

    def query(
        self,
        xy: np.ndarray,
        *,
        fz_n: np.ndarray | float | None = None,
        kappa: np.ndarray | float | None = None,
        alpha: np.ndarray | float | None = None,
        k_tire_n_per_m: np.ndarray | float = 1.2e5,
    ) -> SurfaceQueryResult:
        """Evaluate height, gradient, normal, and terramechanics at ``xy``."""
        pts = np.asarray(xy, dtype=float)
        is_1d = pts.ndim == 1
        pts_b = pts[None, :] if is_1d else pts
        x, y = pts_b[..., 0], pts_b[..., 1]
        h = np.asarray(self.height_fn(x, y), dtype=float)
        if self.grad_fn is not None:
            gx, gy = self.grad_fn(x, y)
        else:
            d = self.grad_eps
            gx = (self.height_fn(x + d, y) - self.height_fn(x - d, y)) / (2.0 * d)
            gy = (self.height_fn(x, y + d) - self.height_fn(x, y - d)) / (2.0 * d)
        grad = np.stack((gx, gy), axis=-1)
        opts = _TerramechQueryOpts(
            fz_n, kappa, alpha, k_tire_n_per_m, self.k_soil_eff, self.class_id, self.confidence
        )
        if is_1d:
            return _populate_terramech_query(
                float(h.reshape(-1)[0]), grad.reshape(2), self.params, opts
            )
        return _populate_terramech_query(h, grad, self.params, opts)


@dataclass
class GroundSurfaceAdapter:
    """Adapter exposing ``evader_py.estimation.ground.GroundSurface`` as a ``TerrainSurface``."""

    ground: GroundSurface = field(default_factory=GroundSurface)
    params: TerramechParams = field(default_factory=TerramechParams)
    ref_sigma_m: float = 0.25
    k_soil_eff: float = 1.0e6
    class_id: int = 0

    def query(
        self,
        xy: np.ndarray,
        *,
        fz_n: np.ndarray | float | None = None,
        kappa: np.ndarray | float | None = None,
        alpha: np.ndarray | float | None = None,
        k_tire_n_per_m: np.ndarray | float = 1.2e5,
    ) -> SurfaceQueryResult:
        """Evaluate polynomial ``GroundSurface`` height, slope, and uncertainty-mapped confidence."""
        pts = np.asarray(xy, dtype=float)
        is_1d = pts.ndim == 1
        flat_pts = pts.reshape(-1, 2)
        n = len(flat_pts)
        h_flat = np.empty(n, dtype=float)
        grad_flat = np.empty((n, 2), dtype=float)
        conf_flat = np.empty(n, dtype=float)
        has_fit = self.ground.count >= self.ground.min_samples
        cov = self.ground.covariance() if has_fit else None

        for idx in range(n):
            px, py = float(flat_pts[idx, 0]), float(flat_pts[idx, 1])
            h_flat[idx] = self.ground.z(px, py)
            gx, gy = self.ground.slope(px, py)
            grad_flat[idx, 0], grad_flat[idx, 1] = gx, gy
            if has_fit and cov is not None:
                row = self.ground._row(px, py)
                var_z = max(float(row @ cov @ row), 0.0)
                conf_flat[idx] = 1.0 / (1.0 + var_z / (self.ref_sigma_m * self.ref_sigma_m))
            else:
                conf_flat[idx] = 0.0

        if is_1d:
            opts = _TerramechQueryOpts(
                fz_n,
                kappa,
                alpha,
                k_tire_n_per_m,
                self.k_soil_eff,
                self.class_id,
                float(conf_flat[0]),
            )
            return _populate_terramech_query(float(h_flat[0]), grad_flat[0], self.params, opts)
        lead = pts.shape[:-1]
        opts = _TerramechQueryOpts(
            fz_n,
            kappa,
            alpha,
            k_tire_n_per_m,
            self.k_soil_eff,
            self.class_id,
            conf_flat.reshape(lead),
        )
        return _populate_terramech_query(
            h_flat.reshape(lead), grad_flat.reshape((*lead, 2)), self.params, opts
        )
