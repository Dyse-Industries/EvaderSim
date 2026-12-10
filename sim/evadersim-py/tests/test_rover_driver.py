"""Unit tests for ``evadersim_py.mock_operator``."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from evadersim_py.mock_operator import (
    _compute_sticks,
    apply_drive,
    forward_target,
    load_rc,
    path_length_m,
    path_waypoints,
    rover_state,
)


def test_forward_target_north_and_east() -> None:
    """forward_target projects distance along yaw_deg (0=north, 90=east)."""
    n, e = forward_target({"n": 3.0, "e": 0.0, "yaw_deg": 0.0}, 4.0)
    assert n == pytest.approx(7.0)
    assert e == pytest.approx(0.0, abs=1e-9)

    n2, e2 = forward_target({"n": 0.0, "e": 0.0, "yaw_deg": 90.0}, 5.0)
    assert n2 == pytest.approx(0.0, abs=1e-9)
    assert e2 == pytest.approx(5.0)


def test_path_waypoints_and_length() -> None:
    """Closed-path shapes produce non-empty waypoints with positive path length."""
    pose = {"n": 3.0, "e": 0.0, "yaw_deg": 0.0}
    for shape in ("rectangle", "triangle", "asterisk"):
        wps = path_waypoints(shape, 8.0, pose, seed=1)
        assert len(wps) >= 4
        assert path_length_m(wps, pose) > 8.0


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


def test_compute_sticks_steers_toward_target() -> None:
    """_compute_sticks commands positive steer for a target to the right."""
    steer, throttle = _compute_sticks(0.0, 0.0, 0.0, 0.0, (5.0, 5.0), 1.5)
    assert steer > 0.0
    assert throttle > 0.0
    assert abs(steer) <= 1.0
    assert throttle <= 1.0


def test_load_rc_and_apply_drive_replay(tmp_path: Path) -> None:
    """apply_drive replays RC rows and stops sticks on completion."""
    rc_file = tmp_path / "rc.jsonl"
    rc_file.write_text(
        json.dumps({"t": 0.0, "steer": 0.2, "throttle": 0.5}) + "\n",
        encoding="utf-8",
    )
    rows = load_rc(rc_file)
    sent: list[tuple[float, float]] = []

    class FakeSticks:
        def send(self, steer: float, throttle: float) -> None:
            sent.append((steer, throttle))

        def stop(self) -> None:
            sent.append((0.0, 0.0))

    run: dict[str, object] = {}
    apply_drive(
        {},
        {"n": 0.0, "e": 0.0, "yaw_deg": 0.0},
        "",
        lambda: False,
        FakeSticks(),
        run,
        rows,
        str(rc_file),
    )  # type: ignore[arg-type]
    assert run["rc_file"] == str(rc_file)
    assert sent[0] == (0.2, 0.5)
    assert sent[-1] == (0.0, 0.0)
    assert math.isfinite(sent[0][0])
