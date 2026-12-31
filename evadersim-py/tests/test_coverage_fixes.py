"""Unit tests for seed variation, MIN_EXPECTED_RTF forwarding, and lighting fail-fast."""

from __future__ import annotations

import sys
import types
import unittest
from pathlib import Path
from unittest import mock

import yaml

from evader_py.goals import SWEEP_SHAPES, make_shape
from evader_py.scenario import Scenario
from evadersim_py.gz import world_controls


class CoverageFixesTests(unittest.TestCase):
    """Verify seed variation, compose env forwarding, and lighting fail-fast."""

    def test_make_shape_varies_with_seed_for_all_shapes(self) -> None:
        """Every sweep shape produces distinct points for different seeds."""
        for shape in SWEEP_SHAPES:
            p0 = make_shape(shape, 8.0, 0)
            p1 = make_shape(shape, 8.0, 1)
            p2 = make_shape(shape, 8.0, 2)
            self.assertNotEqual(p0, p1, shape)
            self.assertNotEqual(p1, p2, shape)

    def test_case_name_includes_nonzero_seed(self) -> None:
        """Non-zero seeds get distinct case names while seed 0 stays unchanged."""
        scenarios = list(
            Scenario.sweep_walr(
                ["rover"],
                ["air_ground"],
                [""],
                shapes=["rectangle"],
                sizes=["small"],
                speeds=["nominal"],
                seeds=2,
            )
        )
        self.assertEqual(len(scenarios), 2)
        self.assertFalse(scenarios[0].case_name().endswith("_s0"))
        self.assertTrue(scenarios[1].case_name().endswith("_s1"))
        self.assertNotEqual(scenarios[0].case_name(), scenarios[1].case_name())

    def test_compose_forwards_min_expected_rtf(self) -> None:
        """The scenario compose service passes MIN_EXPECTED_RTF through."""
        compose_path = Path(__file__).resolve().parents[1] / "docker" / "compose.yaml"
        data = yaml.safe_load(compose_path.read_text(encoding="utf-8"))
        env = data["services"]["scenario"]["environment"]
        self.assertIn("MIN_EXPECTED_RTF", env)

    def test_world_controls_exits_when_lighting_fails(self) -> None:
        """world_controls.main exits non-zero if applying the requested lighting fails."""
        fake_gz = types.ModuleType("gz")
        fake_transport = types.ModuleType("gz.transport13")
        fake_transport.Node = mock.MagicMock()  # type: ignore[attr-defined]
        fake_gz.transport13 = fake_transport  # type: ignore[attr-defined]
        with (
            mock.patch.dict(sys.modules, {"gz": fake_gz, "gz.transport13": fake_transport}),
            mock.patch.object(world_controls, "apply_lighting", return_value=False),
            self.assertRaises(SystemExit) as ctx,
        ):
            world_controls.main(["--world", "air_ground", "--lighting", "cave"])
        self.assertEqual(ctx.exception.code, 1)


if __name__ == "__main__":
    unittest.main()
