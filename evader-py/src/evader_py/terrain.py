"""Named prior terrain map parameters and differentiable terramechanic surfaces."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Literal, Protocol

import numpy as np
from pydantic import Field, NonNegativeFloat, PositiveFloat

from evader_py.evader_model import EvaderModel

TERRAINS_DIR = Path(__file__).resolve().parent / "assets" / "params" / "terrains"
DEFAULT_TERRAIN = "flat"

HeightFn = Callable[[np.ndarray, np.ndarray], np.ndarray]


class TerramechanicParams(EvaderModel):
    """Terramechanic surface heightfield, normal-foundation, and Pacejka traction parameters."""

    name: str = "flat"
    heightfield_kind: Literal["flat", "sinusoid"] = "flat"
    amplitude_m: float = 0.0
    freq_x: float = 1.0
    freq_y: float = 1.0
    grad_eps: PositiveFloat = 1e-4

    k_n: PositiveFloat = 1.8e6  # elastic-foundation normal stiffness (N/m^3)
    c_n: NonNegativeFloat = 4.5e4  # elastic-foundation normal damping (N*s/m^3)
    mu: PositiveFloat = 0.85  # tire-ground friction coefficient
    c_kappa_bar: PositiveFloat = 12.0  # normalized longitudinal stiffness C_kappa / F_z
    c_alpha_bar: PositiveFloat = 10.0  # normalized cornering stiffness C_alpha / F_z (rad^-1)
    pacejka_C: float = Field(1.5, gt=0.0, le=2.0)  # Magic Formula shape factor C (with B = 1/C)
    pacejka_E: float = Field(0.0, le=1.0)  # Magic Formula curvature factor (0 for baseline)
    gamma: float = Field(1.0, gt=0.0, le=1.0)  # load-sensitivity exponent (1.0 = linear baseline)
    fz0: PositiveFloat = 11.0  # nominal static wheel load (N) for sublinear mode
    slip_eps: PositiveFloat = 1e-6  # small-slip guard for Phi(sigma)/sigma


def _build_height_fn(params: TerramechanicParams) -> HeightFn:
    if params.heightfield_kind == "flat":
        return lambda x, y: np.zeros_like(np.asarray(x, dtype=float), dtype=float)
    if params.heightfield_kind == "sinusoid":
        amp = params.amplitude_m
        fx = params.freq_x
        fy = params.freq_y
        return lambda x, y: amp * np.sin(fx * x) * np.cos(fy * y)
    raise ValueError(f"unsupported heightfield_kind: {params.heightfield_kind!r}")


class TerramechanicSurface(Protocol):
    """Interface for a parameterized terramechanic terrain surface."""

    def height_and_normal(self, xy: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Evaluate ground elevation z_g (...,) and upward unit normal n_g (..., 3) at xy (..., 2)."""
        ...

    def normal_stress(self, xi: np.ndarray, xi_dot: np.ndarray, xy: np.ndarray) -> np.ndarray:
        """Evaluate pointwise normal contact pressure p_n(xi, xi_dot) >= 0 at xy (..., 2)."""
        ...

    def tire_forces(
        self,
        kappa_hat: np.ndarray,
        alpha_hat: np.ndarray,
        fz: np.ndarray,
        xy: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Evaluate tire-frame longitudinal and lateral forces (Fx, Fy) for shape (4,) wheels."""
        ...


@dataclass(frozen=True)
class ParameterizedTerramechanicSurface:
    """Differentiable heightfield + Winkler foundation + normal-scaled Pacejka surface."""

    height_fn: HeightFn = lambda x, y: np.zeros_like(np.asarray(x, dtype=float), dtype=float)
    params: TerramechanicParams = field(default_factory=TerramechanicParams)
    grad_eps: float = 1e-4

    @classmethod
    def from_params(cls, params: TerramechanicParams) -> ParameterizedTerramechanicSurface:
        """Build a surface from a ``TerramechanicParams`` instance."""
        return cls(
            height_fn=_build_height_fn(params),
            params=params,
            grad_eps=params.grad_eps,
        )

    @classmethod
    def from_json(cls, text: str) -> ParameterizedTerramechanicSurface:
        """Build a surface from a JSON string matching ``TerramechanicParams``."""
        return cls.from_params(TerramechanicParams.model_validate_json(text))

    def height_and_normal(self, xy: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return terrain height and unit surface normal at ``xy``."""
        x = xy[..., 0]
        y = xy[..., 1]
        d = self.grad_eps
        z = self.height_fn(x, y)
        dz_dx = (self.height_fn(x + d, y) - self.height_fn(x - d, y)) / (2.0 * d)
        dz_dy = (self.height_fn(x, y + d) - self.height_fn(x, y - d)) / (2.0 * d)
        norm = np.sqrt(1.0 + dz_dx * dz_dx + dz_dy * dz_dy)
        n_g = np.stack((-dz_dx / norm, -dz_dy / norm, 1.0 / norm), axis=-1)
        return z, n_g

    def normal_stress(self, xi: np.ndarray, xi_dot: np.ndarray, xy: np.ndarray) -> np.ndarray:
        """Compute non-negative Kelvin-Voigt normal contact stress."""
        del xy
        p = self.params
        return np.maximum(p.k_n * xi + p.c_n * xi_dot, 0.0)

    def tire_forces(
        self,
        kappa_hat: np.ndarray,
        alpha_hat: np.ndarray,
        fz: np.ndarray,
        xy: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Compute longitudinal and lateral tire forces from slip and normal load."""
        del xy
        p = self.params
        fz_pos = np.maximum(fz, 0.0)
        mu_fz = np.maximum(p.mu * fz_pos, 1e-9)

        if p.gamma == 1.0:
            sigma_x = (p.c_kappa_bar * kappa_hat) / p.mu
            sigma_y = (p.c_alpha_bar * np.tan(alpha_hat)) / p.mu
        else:
            scale = np.power(np.maximum(fz_pos / p.fz0, 1e-9), p.gamma)
            c_k = (p.c_kappa_bar * p.fz0) * scale
            c_a = (p.c_alpha_bar * p.fz0) * scale
            sigma_x = (c_k * kappa_hat) / mu_fz
            sigma_y = (c_a * np.tan(alpha_hat)) / mu_fz

        sigma = np.hypot(sigma_x, sigma_y)
        b_sig = (1.0 / p.pacejka_C) * sigma
        phi = np.sin(p.pacejka_C * np.arctan(b_sig - p.pacejka_E * (b_sig - np.arctan(b_sig))))
        ratio = np.where(sigma < p.slip_eps, 1.0, phi / np.maximum(sigma, p.slip_eps))

        fx = p.mu * fz_pos * ratio * sigma_x
        fy = p.mu * fz_pos * ratio * sigma_y
        return fx, fy


def terrain_param_path(terrain: str = DEFAULT_TERRAIN) -> Path:
    """Return ``assets/params/terrains/<terrain>.json``."""
    return TERRAINS_DIR / f"{terrain}.json"


def load_terrain_params(terrain: str = DEFAULT_TERRAIN) -> TerramechanicParams:
    """Load ``TerramechanicParams`` by terrain name from the package assets."""
    path = terrain_param_path(terrain)
    if not path.is_file():
        raise FileNotFoundError(f"no terrain model {terrain!r}: {path}")
    return TerramechanicParams.load(path)


def load_terrain(terrain: str = DEFAULT_TERRAIN) -> ParameterizedTerramechanicSurface:
    """Load a ``ParameterizedTerramechanicSurface`` by terrain name."""
    return ParameterizedTerramechanicSurface.from_params(load_terrain_params(terrain))


FLAT_SURFACE = load_terrain("flat")
HILLS_SURFACE = load_terrain("hills")
