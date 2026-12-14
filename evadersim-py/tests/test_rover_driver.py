"""Unit tests for ``evadersim_py.mock_operator``."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from evadersim_py.mock_operator import path_length_m, rover_state


def test_path_length_from_pose() -> None:
    """Path length sums the legs from the pose through each waypoint."""
    pose = {"n": 0.0, "e": 0.0, "yaw_deg": 0.0}
    assert path_length_m([(3.0, 4.0), (3.0, 0.0)], pose) == pytest.approx(9.0)


def test_rover_state_reads_truth_jsonl(tmp_path: Path) -> None:
    """rover_state parses the latest rover pose and computes speed."""
    tru = tmp_path / "truth.jsonl"
    tru.write_text(
        json.dumps({"sim_time": 1.0, "rover": {"n": 3.0, "e": 0.0, "yaw_ned": 0.0}})
        + "\n"
        + json.dumps({"sim_time": 2.0, "rover": {"n": 4.5, "e": 0.0, "yaw_ned": 0.0}})
        + "\n",
        encoding="utf-8",
    )
    st = rover_state(str(tru))
    assert st is not None
    t, n, e, yaw, speed = st
    assert t == pytest.approx(2.0)
    assert n == pytest.approx(4.5)
    assert e == pytest.approx(0.0)
    assert yaw == pytest.approx(0.0)
    assert speed == pytest.approx(1.5)
