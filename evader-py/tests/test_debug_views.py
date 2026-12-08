"""Trail decimation and the drawable covariance of the Foxglove debug node."""

from __future__ import annotations

import numpy as np
import pytest

from evader_py.estimation.debug_views import Sample, Trail, drawable_covariance


def _sample(x: float) -> Sample:
    return Sample(0, x, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)


def test_step_rejects_a_small_move() -> None:
    """A sample inside the step does not extend the trail."""
    trail = Trail(0.05, 10)
    assert trail.add(_sample(0.0))
    assert not trail.add(_sample(0.04))
    assert len(trail.points) == 1


def test_step_keeps_a_moved_sample() -> None:
    """A sample past the step is the new end of the trail."""
    trail = Trail(0.05, 10)
    trail.add(_sample(0.0))
    assert trail.add(_sample(0.05))
    assert trail.points[-1].x == 0.05


def test_cap_drops_the_oldest() -> None:
    """Past max_points, the oldest sample is gone and the newest remains."""
    trail = Trail(0.0, 2)
    for x in (1.0, 2.0, 3.0):
        trail.add(_sample(x))
    assert [p.x for p in trail.points] == [2.0, 3.0]


def test_bad_limits_are_refused() -> None:
    """A negative step or an empty cap is a configuration error."""
    with pytest.raises(ValueError):
        Trail(-0.1, 10)
    with pytest.raises(ValueError):
        Trail(0.05, 0)


def test_unmeasured_axes_become_zero() -> None:
    """The estimator's -1 axes (z, roll, pitch) are 0; x, y, yaw keep their values."""
    c = np.zeros((6, 6))
    c[2, 2] = c[3, 3] = c[4, 4] = -1.0
    c[0, 0], c[1, 1], c[5, 5] = 0.04, 0.09, 0.01
    c[0, 1] = c[1, 0] = 0.02
    c[0, 5] = c[5, 0] = 0.003
    out = np.array(drawable_covariance(c.reshape(-1).tolist())).reshape(6, 6)
    expected = c.copy()
    expected[2, 2] = expected[3, 3] = expected[4, 4] = 0.0
    assert np.array_equal(out, expected)
    assert (np.diag(out) >= 0.0).all()


def test_all_unmeasured_is_all_zero() -> None:
    """An observation with no covariance at all draws no ellipse."""
    out = drawable_covariance(-np.eye(6))
    assert out == [0.0] * 36
