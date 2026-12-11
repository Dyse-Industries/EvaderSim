"""Ground surface fit: flat before enough samples, exact on a quadratic, slope by derivative."""

from __future__ import annotations

import numpy as np
import pytest

from evader_py.estimation.ground import GroundSurface, slope_from_normal


def _hill(x: float, y: float) -> float:
    return 0.5 + 0.02 * x - 0.01 * y + 0.001 * x * x


def _fitted(rng: np.random.Generator, noise_m: float = 0.0) -> GroundSurface:
    ground = GroundSurface()
    for x, y in rng.uniform(-20.0, 20.0, size=(200, 2)):
        ground.add(x, y, _hill(x, y) + rng.normal(0.0, noise_m))
    return ground


def test_flat_at_zero_until_min_samples() -> None:
    """Fewer than 3 per term leaves z = 0 and slope 0."""
    ground = GroundSurface()
    for k in range(ground.min_samples - 1):
        ground.add(float(k), 0.0, 1.0)
    assert ground.z(3.0, 4.0) == 0.0
    assert ground.slope(3.0, 4.0) == (0.0, 0.0)


def test_recovers_a_quadratic_and_its_slope() -> None:
    """Noise-free samples of a quadratic give back its height and gradient."""
    ground = _fitted(np.random.default_rng(1))
    assert ground.z(5.0, -3.0) == pytest.approx(_hill(5.0, -3.0), abs=1e-3)
    assert ground.slope(5.0, -3.0) == pytest.approx((0.02 + 0.002 * 5.0, -0.01), abs=1e-4)
    assert ground.rms_residual() < 1e-3


def test_noisy_samples_average_out() -> None:
    """0.2 m per-sample noise over 200 samples: height within a few cm, rms near the noise."""
    ground = _fitted(np.random.default_rng(2), noise_m=0.2)
    assert ground.z(0.0, 0.0) == pytest.approx(0.5, abs=0.08)
    assert ground.rms_residual() == pytest.approx(0.2, abs=0.04)


def test_slopes_alone_recover_the_shape_and_sigma_shrinks() -> None:
    """Slopes fix all terms but the constant; heights then fix it and shrink sigma_z."""
    rng = np.random.default_rng(3)
    ground = GroundSurface()
    pts = rng.uniform(-20.0, 20.0, size=(200, 2))
    for x, y in pts:
        ground.add_slope(x, y, 0.02 + 0.002 * x, -0.01, sigma=0.01)
    assert ground.slope(5.0, -3.0) == pytest.approx((0.03, -0.01), abs=1e-4)
    before = ground.sigma_z(0.0, 0.0)
    for x, y in pts:
        ground.add(x, y, _hill(x, y), sigma=0.2)
    assert ground.z(5.0, -3.0) == pytest.approx(_hill(5.0, -3.0), abs=0.05)
    assert ground.sigma_z(0.0, 0.0) < before


def test_slope_from_normal() -> None:
    """Tilted up axis gives the slope, a flipped one the same, near horizontal None."""
    assert slope_from_normal(np.array([0.1, 0.0, 1.0])) == pytest.approx((-0.1, 0.0))
    assert slope_from_normal(np.array([-0.1, 0.0, -1.0])) == pytest.approx((-0.1, 0.0))
    assert slope_from_normal(np.array([1.0, 0.0, 0.1])) is None
