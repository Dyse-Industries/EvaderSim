"""Unit tests for sim-clock RTF measurement."""

from __future__ import annotations

import unittest

from evadersim_py.scenario_runner import compute_rtf


class ComputeRtfTests(unittest.TestCase):
    """rtf = sim_span / wall_span from matched clock endpoints."""

    def test_nominal_rtf(self) -> None:
        """Equal sim and wall spans yield RTF 1."""
        stats = compute_rtf(sim_start=10.0, sim_end=60.0, wall_start=100.0, wall_end=150.0)
        self.assertAlmostEqual(stats["rtf"], 1.0)
        self.assertAlmostEqual(stats["sim_span_s"], 50.0)
        self.assertAlmostEqual(stats["wall_span_s"], 50.0)
        self.assertAlmostEqual(stats["sim_start_s"], 10.0)
        self.assertAlmostEqual(stats["sim_end_s"], 60.0)

    def test_slow_rtf(self) -> None:
        """Longer wall span than sim span yields RTF below 1."""
        stats = compute_rtf(sim_start=15.0, sim_end=45.0, wall_start=0.0, wall_end=150.0)
        self.assertAlmostEqual(stats["rtf"], 0.2)
        self.assertLess(stats["rtf"], 0.5)

    def test_rejects_nonpositive_sim_span(self) -> None:
        """Zero or negative sim span is rejected."""
        with self.assertRaises(ValueError):
            compute_rtf(sim_start=10.0, sim_end=10.0, wall_start=0.0, wall_end=1.0)

    def test_rejects_nonpositive_wall(self) -> None:
        """Zero wall span is rejected."""
        with self.assertRaises(ValueError):
            compute_rtf(sim_start=1.0, sim_end=2.0, wall_start=5.0, wall_end=5.0)


if __name__ == "__main__":
    unittest.main()
