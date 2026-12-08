"""Measurement update covariance (Joseph form)."""

from __future__ import annotations

import numpy as np

from evader_py.estimation.ekf import Estimate, apply, innovation


def _case(r_scale: float) -> tuple[Estimate, np.ndarray, np.ndarray]:
    rng = np.random.default_rng(3)
    a = rng.normal(size=(4, 4))
    estimate = Estimate(("X", "Y", "phi", "v"), np.zeros(4), a @ a.T + 0.1 * np.eye(4))
    jacobian = rng.normal(size=(8, 4))
    shared = np.kron(np.ones((4, 4)), np.diag([7.3**2, 4.7**2]))
    noise = r_scale**2 * np.eye(8) + shared
    return estimate, jacobian, noise


def test_joseph_matches_short_form_for_the_optimal_gain() -> None:
    """With the optimal gain, Joseph and (I - KH)P agree."""
    estimate, jacobian, noise = _case(1.0)
    innov = innovation(estimate, np.ones(8), np.zeros(8), noise, jacobian)
    gain = np.linalg.solve(innov.covariance, jacobian @ estimate.covariance).T
    short = (np.eye(4) - gain @ jacobian) @ estimate.covariance
    np.testing.assert_allclose(apply(estimate, innov).covariance, short, atol=1e-9)


def test_posterior_stays_symmetric_and_positive_with_badly_conditioned_r() -> None:
    """A shared camera-pose block in R (cond > 1e3) keeps the posterior symmetric and positive."""
    estimate, jacobian, noise = _case(0.3)
    assert np.linalg.cond(noise) > 1e3
    posterior = apply(estimate, innovation(estimate, np.ones(8), np.zeros(8), noise, jacobian))
    np.testing.assert_array_equal(posterior.covariance, posterior.covariance.T)
    assert np.linalg.eigvalsh(posterior.covariance).min() > 0.0
