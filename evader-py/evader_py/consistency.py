#!/usr/bin/env python
"""NEES and NIS consistency statistics for the car filter.

NEES is ``eᵀ P⁻¹ e`` with ``e`` the estimate minus the true state, on chosen
state names. NIS is ``νᵀ S⁻¹ ν`` with ``ν`` the innovation and ``S`` its
covariance (``evader_py.ekf.Innovation``). Averaged over N independent runs,
N times the average is chi-square with N times the degrees of freedom when
the filter is consistent [Bar-Shalom, Li and Kirubarajan, *Estimation with
Applications to Tracking and Navigation*, 2001, §5.4].

Truth enters only here, after the filter has run. Nothing in this module
feeds the filter. The bands are statistics, not pass thresholds.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence, Tuple

import numpy as np

ANGLE_NAMES = ("phi",)
DEFAULT_NEES_NAMES = ("X", "Y", "phi", "v")


def state_error(
    names: Sequence[str], estimate: np.ndarray, truth: np.ndarray, angles: Sequence[str] = ANGLE_NAMES
) -> np.ndarray:
    """Estimate minus truth, with angles wrapped to (-pi, pi]."""
    error = np.asarray(estimate, dtype=float) - np.asarray(truth, dtype=float)
    for i, name in enumerate(names):
        if name in angles:
            error[i] = math.remainder(error[i], 2.0 * math.pi)
    return error


def quadratic_form(vector: np.ndarray, covariance: np.ndarray) -> float:
    """``vᵀ C⁻¹ v``. Raises when ``C`` is not positive definite."""
    v = np.asarray(vector, dtype=float).reshape(-1)
    factor = np.linalg.cholesky(np.asarray(covariance, dtype=float))
    w = np.linalg.solve(factor, v)
    return float(w @ w)


def nees(
    names: Sequence[str],
    mean: np.ndarray,
    covariance: np.ndarray,
    truth_names: Sequence[str],
    truth: np.ndarray,
    on: Sequence[str] = DEFAULT_NEES_NAMES,
) -> float:
    """NEES on the names in ``on``, using the marginal covariance of those names."""
    names = tuple(names)
    truth_names = tuple(truth_names)
    i = [names.index(n) for n in on]
    j = [truth_names.index(n) for n in on]
    error = state_error(on, np.asarray(mean)[i], np.asarray(truth)[j])
    return quadratic_form(error, np.asarray(covariance)[np.ix_(i, i)])


def nis(innovation) -> float:
    """NIS of one ``evader_py.ekf.Innovation``. Degrees of freedom are ``residual.size``."""
    return quadratic_form(innovation.residual, innovation.covariance)


def chi2_cdf(x: float, dof: float) -> float:
    """Chi-square distribution function, the regularized lower incomplete gamma P(dof/2, x/2)."""
    if x <= 0.0:
        return 0.0
    return _gamma_p(0.5 * dof, 0.5 * x)


def chi2_quantile(p: float, dof: float) -> float:
    """Chi-square quantile by bisection on ``chi2_cdf``."""
    if not 0.0 < p < 1.0 or dof <= 0:
        raise ValueError("p in (0, 1) and dof > 0")
    low, high = 0.0, max(1.0, dof)
    while chi2_cdf(high, dof) < p:
        high *= 2.0
    for _ in range(200):
        mid = 0.5 * (low + high)
        if chi2_cdf(mid, dof) < p:
            low = mid
        else:
            high = mid
        if high - low <= 1e-10 * max(1.0, high):
            break
    return 0.5 * (low + high)


@dataclass(frozen=True)
class Band:
    """Two-sided band for the average of ``runs`` statistics with ``dof`` each."""

    dof: float
    runs: int
    confidence: float
    low: float
    high: float

    def where(self, value: float) -> str:
        if not math.isfinite(value):
            return "not finite"
        if value < self.low:
            return "below"
        if value > self.high:
            return "above"
        return "inside"


def average_band(dof: float, runs: int, confidence: float = 0.95) -> Band:
    """Band on the run-average: chi-square with ``runs * dof`` degrees, divided by ``runs``."""
    if runs < 1:
        raise ValueError("runs >= 1")
    tail = 0.5 * (1.0 - confidence)
    total = runs * dof
    return Band(
        dof,
        runs,
        confidence,
        chi2_quantile(tail, total) / runs,
        chi2_quantile(1.0 - tail, total) / runs,
    )


def summarize(values: np.ndarray, dof: np.ndarray, confidence: float = 0.95) -> dict:
    """Per-step summary over runs.

    ``values`` has shape (runs, steps), ``nan`` where a run has no value at a
    step. ``dof`` has the same shape. Reports the run-average normalized by
    degrees of freedom, and where it falls in the band for the runs present.
    """
    values = np.asarray(values, dtype=float)
    dof = np.asarray(dof, dtype=float)
    steps = values.shape[1]
    per_dof = np.full(steps, np.nan)
    low = np.full(steps, np.nan)
    high = np.full(steps, np.nan)
    inside = 0
    counted = 0
    for k in range(steps):
        present = np.isfinite(values[:, k]) & np.isfinite(dof[:, k]) & (dof[:, k] > 0)
        runs = int(present.sum())
        if runs == 0:
            continue
        d = float(dof[present, k].mean())
        band = average_band(d, runs, confidence)
        avg = float(values[present, k].mean())
        per_dof[k] = avg / d
        low[k] = band.low / d
        high[k] = band.high / d
        counted += 1
        inside += band.where(avg) == "inside"
    return {
        "per_dof": per_dof,
        "band_low_per_dof": low,
        "band_high_per_dof": high,
        "steps_counted": counted,
        "fraction_inside": (inside / counted) if counted else math.nan,
        "confidence": confidence,
    }


def _gamma_p(a: float, x: float) -> float:
    """Regularized lower incomplete gamma: series below a + 1, continued fraction above."""
    log_front = -x + a * math.log(x) - math.lgamma(a)
    if x < a + 1.0:
        term = 1.0 / a
        total = term
        n = a
        for _ in range(10000):
            n += 1.0
            term *= x / n
            total += term
            if abs(term) < abs(total) * 1e-15:
                break
        return total * math.exp(log_front)
    tiny = 1e-300
    b = x + 1.0 - a
    c = 1.0 / tiny
    d = 1.0 / b
    h = d
    for i in range(1, 10000):
        an = -i * (i - a)
        b += 2.0
        d = an * d + b
        d = tiny if abs(d) < tiny else d
        c = b + an / c
        c = tiny if abs(c) < tiny else c
        d = 1.0 / d
        delta = d * c
        h *= delta
        if abs(delta - 1.0) < 1e-15:
            break
    return 1.0 - math.exp(log_front) * h


def self_check() -> None:
    """Algebra and a sampled check of the band. Not a filter trial."""
    rng = np.random.default_rng(1)
    # Known chi-square quantiles: dof 4 at 0.025 and 0.975 are 0.4844 and 11.1433.
    for p, dof, expected in ((0.025, 4, 0.4844), (0.975, 4, 11.1433), (0.975, 80, 106.629)):
        got = chi2_quantile(p, dof)
        if abs(got - expected) / expected > 1e-3:
            raise AssertionError(f"chi2_quantile({p}, {dof}) = {got}, expected about {expected}")
    if abs(math.remainder(3.0 * math.pi, 2.0 * math.pi)) - math.pi > 1e-12:
        raise AssertionError("angle wrap")
    covariance = np.diag([0.04, 0.09, 0.01, 0.25])
    factor = np.linalg.cholesky(covariance)
    runs, steps = 30, 200
    values = np.empty((runs, steps))
    for r in range(runs):
        for k in range(steps):
            e = factor @ rng.standard_normal(4)
            values[r, k] = quadratic_form(e, covariance)
    out = summarize(values, np.full_like(values, 4.0))
    if not 0.9 <= out["fraction_inside"] <= 0.99:
        raise AssertionError(f"sampled consistent errors were inside the 95% band {out['fraction_inside']:.2f} of steps")
    out_big = summarize(4.0 * values, np.full_like(values, 4.0))
    if out_big["fraction_inside"] > 0.05:
        raise AssertionError("errors four times too large were still inside the band")
    print(f"consistency self_check passed (sampled fraction inside 95% band: {out['fraction_inside']:.2f})")
