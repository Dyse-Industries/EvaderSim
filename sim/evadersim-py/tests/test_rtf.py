"""Unit tests for truth RTF measurement."""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from evadersim_py.scenario_runner import rtf_from_truth


def _write_truth(path: Path, sim_times: list[float]) -> None:
    rows = [{"sim_time": t, "rover": {"n": 0.0, "e": 0.0, "yaw_ned": 0.0}} for t in sim_times]
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))


class RtfFromTruth(unittest.TestCase):
    """rtf = sim_span / wall_span from truth.jsonl endpoints."""

    def test_nominal_rtf(self) -> None:
        """Equal sim and wall spans yield RTF 1."""
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "truth.jsonl"
            _write_truth(path, [10.0, 20.0, 60.0])
            stats = rtf_from_truth(path, t_wall_start=100.0, t_wall_end=150.0)
            self.assertAlmostEqual(stats["rtf"], 1.0)
            self.assertAlmostEqual(stats["sim_span_s"], 50.0)
            self.assertAlmostEqual(stats["wall_span_s"], 50.0)

    def test_slow_rtf(self) -> None:
        """Longer wall span than sim span yields RTF below 1."""
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "truth.jsonl"
            _write_truth(path, [0.0, 30.0])
            stats = rtf_from_truth(path, t_wall_start=0.0, t_wall_end=150.0)
            self.assertAlmostEqual(stats["rtf"], 0.2)
            self.assertLess(stats["rtf"], 0.5)

    def test_rejects_single_row(self) -> None:
        """One truth row cannot define a sim span."""
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "truth.jsonl"
            _write_truth(path, [1.0])
            with self.assertRaises(ValueError):
                rtf_from_truth(path, 0.0, 1.0)

    def test_rejects_nonpositive_wall(self) -> None:
        """Zero wall span is rejected."""
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "truth.jsonl"
            _write_truth(path, [1.0, 2.0])
            with self.assertRaises(ValueError):
                rtf_from_truth(path, 5.0, 5.0)


if __name__ == "__main__":
    unittest.main()
