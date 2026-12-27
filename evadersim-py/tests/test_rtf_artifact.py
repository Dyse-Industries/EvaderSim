"""Optional check: recompute RTF from a finished run's ``run.json``."""

from __future__ import annotations

import json
import os
import unittest
from pathlib import Path

from evadersim_py.scenario_runner import compute_rtf

# Host path under sim/; set EVADER_RTF_RUN to a results/runs/<id> directory.
_DEFAULT_HINT = Path(__file__).resolve().parents[2] / "sim" / "results"


class RtfArtifact(unittest.TestCase):
    """Recompute RTF from sim_start_s, sim_end_s, and wall_span_s stored in run.json."""

    def test_recompute_matches_run_json(self) -> None:
        """Optional live-run check: clock RTF matches run.json when env is set."""
        raw = os.environ.get("EVADER_RTF_RUN", "").strip()
        if not raw:
            self.skipTest("set EVADER_RTF_RUN to results/runs/<id> to check a live run")
        run_dir = Path(raw)
        if not run_dir.is_dir():
            run_dir = _DEFAULT_HINT / raw
        meta = run_dir / "run.json"
        if not meta.is_file():
            self.fail(f"missing run.json under {run_dir}")
        run = json.loads(meta.read_text(encoding="utf-8"))
        stats = compute_rtf(
            float(run["sim_start_s"]),
            float(run["sim_end_s"]),
            0.0,
            float(run["wall_span_s"]),
        )
        self.assertIn("rtf", run)
        self.assertAlmostEqual(stats["rtf"], float(run["rtf"]), places=2)
        min_rtf = os.environ.get("MIN_EXPECTED_RTF", "").strip()
        if min_rtf:
            self.assertGreaterEqual(
                float(run["rtf"]),
                float(min_rtf),
                f"Sim too slow: RTF={run['rtf']:.2f} (expected >= {float(min_rtf):.2f})",
            )


if __name__ == "__main__":
    unittest.main()
