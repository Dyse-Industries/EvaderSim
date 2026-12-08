"""Distance decimation and the length cap of a vehicle trail."""

from __future__ import annotations

import unittest

from evadersim_py.path_trail import Sample, Trail


def _sample(x: float) -> Sample:
    return Sample(0, 0, x, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)


class TrailTests(unittest.TestCase):
    """A trail keeps moved samples and forgets the oldest past the cap."""

    def test_step_rejects_a_small_move(self) -> None:
        """A sample inside the step does not extend the trail."""
        trail = Trail(0.05, 10)
        self.assertTrue(trail.add(_sample(0.0)))
        self.assertFalse(trail.add(_sample(0.04)))
        self.assertEqual(len(trail.points), 1)

    def test_step_keeps_a_moved_sample(self) -> None:
        """A sample past the step is the new end of the trail."""
        trail = Trail(0.05, 10)
        trail.add(_sample(0.0))
        self.assertTrue(trail.add(_sample(0.05)))
        self.assertEqual(trail.points[-1].x, 0.05)

    def test_cap_drops_the_oldest(self) -> None:
        """Past max_points, the oldest sample is gone and the newest remains."""
        trail = Trail(0.0, 2)
        trail.add(_sample(1.0))
        trail.add(_sample(2.0))
        trail.add(_sample(3.0))
        self.assertEqual([p.x for p in trail.points], [2.0, 3.0])
