"""Ground surface: z = f(x, y) in the map, a 2D polynomial fit live by least squares.

Samples are ground heights under the beacon (a detector pose fix's map z minus the beacon's
height above the ground) and ground slopes from the beacon's up axis. Weighted normal equations
accumulate per sample; the solve has a small ridge toward all-zero coefficients, so too few
samples read as flat ground at z = 0.
"""

from __future__ import annotations

import numpy as np


class GroundSurface:
    """Polynomial ground height in the map. ``order`` 2 has 6 terms."""

    def __init__(self, order: int = 2, scale_m: float = 20.0, ridge: float = 1e-3) -> None:
        """Start flat at z = 0 with no samples. ``scale_m`` conditions the powers of x, y."""
        self.powers = [(i, j) for i in range(order + 1) for j in range(order + 1 - i)]
        self.scale = float(scale_m)
        self.min_samples = 3 * len(self.powers)
        self.ridge = float(ridge)
        self.ata = self.ridge * np.eye(len(self.powers))
        self.atz = np.zeros(len(self.powers))
        self.zz = 0.0
        self.count = 0  # rows added: 1 per height, 2 per slope
        self.coeff = np.zeros(len(self.powers))

    def _row(self, x: float, y: float) -> np.ndarray:
        u, w = x / self.scale, y / self.scale
        return np.array([u**i * w**j for i, j in self.powers])

    def _accumulate(self, a: np.ndarray, value: float, sigma: float) -> None:
        w = 1.0 / sigma**2
        self.ata += w * np.outer(a, a)
        self.atz += w * a * value
        self.zz += w * value * value
        self.count += 1

    def _refit(self) -> None:
        if self.count >= self.min_samples:
            self.coeff = np.linalg.solve(self.ata, self.atz)

    def add(self, x: float, y: float, z: float, sigma: float = 1.0) -> None:
        """Add one height sample with std ``sigma`` (m); refit once there are ``min_samples``."""
        self._accumulate(self._row(x, y), z, sigma)
        self._refit()

    def add_slope(self, x: float, y: float, dzdx: float, dzdy: float, sigma: float) -> None:
        """Add one ground slope sample (dz/dx, dz/dy), each with std ``sigma``."""
        dx, dy = self.slope_rows(x, y)
        self._accumulate(dx, dzdx, sigma)
        self._accumulate(dy, dzdy, sigma)
        self._refit()

    def covariance(self) -> np.ndarray:
        """Coefficient covariance (samples treated as independent)."""
        return np.linalg.inv(self.ata)

    def sigma_z(self, x: float, y: float) -> float:
        """1-sigma of the fitted height at (x, y)."""
        a = self._row(x, y)
        return float(np.sqrt(a @ self.covariance() @ a))

    def z(self, x: float, y: float) -> float:
        """Ground height at (x, y)."""
        return float(self._row(x, y) @ self.coeff)

    def slope_rows(self, x: float, y: float) -> tuple[np.ndarray, np.ndarray]:
        """Rows that map the coefficients to dz/dx and dz/dy at (x, y): slope samples in a fit."""
        u, w = x / self.scale, y / self.scale
        dx = [i * u ** (i - 1) * w**j if i else 0.0 for i, j in self.powers]
        dy = [j * u**i * w ** (j - 1) if j else 0.0 for i, j in self.powers]
        return np.array(dx) / self.scale, np.array(dy) / self.scale

    def slope(self, x: float, y: float) -> tuple[float, float]:
        """dz/dx and dz/dy at (x, y)."""
        u, w = x / self.scale, y / self.scale
        dx = sum(
            c * i * u ** (i - 1) * w**j
            for c, (i, j) in zip(self.coeff, self.powers, strict=True)
            if i
        )
        dy = sum(
            c * j * u**i * w ** (j - 1)
            for c, (i, j) in zip(self.coeff, self.powers, strict=True)
            if j
        )
        return float(dx) / self.scale, float(dy) / self.scale

    def rms_residual(self) -> float:
        """RMS of (sample - fit) / sigma over all rows (NaN before the first fit)."""
        if self.count < self.min_samples:
            return float("nan")
        c = self.coeff
        sse = self.zz - 2.0 * c @ self.atz + c @ self.ata @ c - self.ridge * c @ c
        return float(np.sqrt(max(sse, 0.0) / self.count))


def slope_from_normal(n: np.ndarray, min_normal_z: float = 0.5) -> tuple[float, float] | None:
    """Ground (dz/dx, dz/dy) from the beacon's up axis in the map; None if it is near horizontal."""
    n = np.asarray(n, dtype=float)
    n = n if n[2] > 0 else -n
    if n[2] < min_normal_z * np.linalg.norm(n):
        return None
    return float(-n[0] / n[2]), float(-n[1] / n[2])
