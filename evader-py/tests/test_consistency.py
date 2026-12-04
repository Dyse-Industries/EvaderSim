"""NEES and NIS statistics (evader_py.consistency). Not a filter trial."""

import math

import numpy as np
import pytest

from evader_py.consistency import chi2_quantile, quadratic_form, summarize


@pytest.mark.parametrize(
    "p, dof, expected", [(0.025, 4, 0.4844), (0.975, 4, 11.1433), (0.975, 80, 106.629)]
)
def test_chi2_quantile(p: float, dof: int, expected: float) -> None:
    """Chi-square quantiles match the tabulated values to 0.1 percent."""
    assert abs(chi2_quantile(p, dof) - expected) / expected <= 1e-3


def test_angle_wrap() -> None:
    """math.remainder wraps three pi back to pi."""
    assert abs(math.remainder(3.0 * math.pi, 2.0 * math.pi)) - math.pi <= 1e-12


def test_band_on_sampled_errors() -> None:
    """Consistent samples stay in the 95 percent band and four-times errors do not."""
    rng = np.random.default_rng(1)
    covariance = np.diag([0.04, 0.09, 0.01, 0.25])
    factor = np.linalg.cholesky(covariance)
    values = np.empty((30, 200))
    for r in range(values.shape[0]):
        for k in range(values.shape[1]):
            values[r, k] = quadratic_form(factor @ rng.standard_normal(4), covariance)
    dof = np.full_like(values, 4.0)
    inside = summarize(values, dof)["fraction_inside"]
    assert 0.9 <= inside <= 0.99, (
        f"consistent errors were inside the 95% band on {inside:.2f} of steps"
    )
    assert summarize(4.0 * values, dof)["fraction_inside"] <= 0.05, (
        "errors four times too large were still inside the band"
    )
