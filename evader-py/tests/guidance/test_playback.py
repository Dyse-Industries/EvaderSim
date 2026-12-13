"""Unit tests for the rover playback schedule."""

from __future__ import annotations

import math
import unittest

import numpy as np

from evader_py.guidance.playback import playback_schedule
from evader_py.vehicles.rover import IX, IY, IYAW, NX, Rover, RoverParams


class DrivePlaybackTest(unittest.TestCase):
    """Segment course, stick command, and duration from [x, y, v] samples."""

    def test_straight_segment_holds_zero_steer(self) -> None:
        """An east leg aligned with the spawn course commands zero steer."""
        p = RoverParams()
        seg = playback_schedule([0.0, 2.0], [0.0, 0.0], [1.0, 1.0], 0.0)[0]
        self.assertEqual(seg.index, 1)
        self.assertAlmostEqual(seg.course_rad, 0.0)
        self.assertAlmostEqual(seg.steer, 0.0)
        self.assertAlmostEqual(seg.throttle, 1.0 / p.top_speed_mps)
        self.assertAlmostEqual(seg.duration_s, 2.0)

    def test_quarter_circle_arc(self) -> None:
        """A sample at 45 degrees off the heading is a quarter-circle arc."""
        p = RoverParams(max_steer_rad=1.2)
        seg = playback_schedule([0.0, 1.0], [0.0, 1.0], [1.0, 1.0], 0.0, p)[0]
        self.assertAlmostEqual(seg.course_rad, math.pi / 2.0)
        self.assertAlmostEqual(seg.duration_s, math.pi / 2.0)
        self.assertAlmostEqual(seg.steer * p.max_steer_rad, math.atan(p.wheelbase_m))

    def test_lag_free_model_reaches_samples(self) -> None:
        """With negligible lags the rover model ends on the last sample."""
        p = RoverParams(steer_time_constant_s=1e-2, speed_time_constant_s=1e-2)
        xs, ys, vs = [0.0, 3.0, 5.0, 6.0], [0.0, 1.0, 3.0, 6.0], [1.0, 1.0, 1.5, 1.0]
        rover = Rover(p)
        state = np.zeros(NX)
        dt = 0.001
        for seg in playback_schedule(xs, ys, vs, 0.0, p):
            u = np.array([seg.steer, seg.throttle])
            for _ in range(round(seg.duration_s / dt)):
                state = state + dt * rover.dynamics(state, u)
        self.assertLess(math.hypot(state[IX] - xs[-1], state[IY] - ys[-1]), 0.05)
        self.assertGreater(abs(state[IYAW]), 0.0)

    def test_rejects_non_positive_speed(self) -> None:
        """A non-positive sample speed is rejected."""
        with self.assertRaises(ValueError):
            playback_schedule([0.0, 1.0], [0.0, 0.0], [1.0, 0.0], 0.0)

    def test_rejects_sample_behind(self) -> None:
        """A sample straight behind the car has no forward arc."""
        with self.assertRaises(ValueError):
            playback_schedule([0.0, -1.0], [0.0, 0.0], [1.0, 1.0], 0.0)
