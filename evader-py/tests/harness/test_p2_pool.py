"""P2 pool distributions contract and empty-cohort check."""

from __future__ import annotations

import json
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path

import pytest

INITIAL_STD_KEYS = (
    "initial_std_X",
    "initial_std_Y",
    "initial_std_phi",
    "initial_std_v",
)
PROCESS_NOISE_KEYS = (
    "process_noise_std_X",
    "process_noise_std_Y",
    "process_noise_std_phi",
    "process_noise_std_v",
)
HARDWARE_GEOMETRY_KEYS = (
    "steer_channel",
    "throttle_channel",
    "steer_rc",
    "throttle_rc",
    "steering_reversed_when_reversing",
    "camera_intrinsics",
    "led_positions_body_m",
)
ENTRY_KEYS = ("n", "mean", "std", "p50", "p95", "max", "samples")


@pytest.mark.p2
def test_p2_distributions_contract(
    harness_root: Path, require_path: Callable[[Path], Path]
) -> None:
    """P2 distributions contract."""
    path = require_path(harness_root / "pool_latest" / "distributions.json")
    distributions = json.loads(path.read_text())
    for key in INITIAL_STD_KEYS:
        assert key in distributions
    for key in PROCESS_NOISE_KEYS:
        assert key in distributions
    assert "cam_sigma_px" in distributions
    assert "centroid_std_px" in distributions
    for key in HARDWARE_GEOMETRY_KEYS:
        assert key not in distributions
    for name, entry in distributions.items():
        for field in ENTRY_KEYS:
            assert field in entry, f"{name}: missing {field}"


@pytest.mark.p2
def test_p2_empty_cohort_exits_nonzero(tmp_path: Path) -> None:
    """P2 empty cohort exits nonzero."""
    empty = tmp_path / "empty"
    empty.mkdir()
    out = tmp_path / "pool"
    result = subprocess.run(
        [sys.executable, "-m", "evader_py.host.pool", str(empty), "--out", str(out)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert result.returncode != 0
    assert not (out / "distributions.json").exists()
