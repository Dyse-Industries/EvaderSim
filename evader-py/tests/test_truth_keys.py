"""Truth rows name the quad ``quad``; runs recorded before 2026-12-08 call it ``iris``."""

from __future__ import annotations

import json

from evader_py.host.analyze.bag_analyze_cli import _truth_line
from evader_py.host.truth_keys import is_truth_row, normalize_truth_row

BODY = {"n": 1.0, "e": 2.0, "d": -20.0, "yaw_ned": 0.1, "roll_enu": 0.0, "pitch_enu": 0.0}


def test_legacy_iris_row_reads_as_quad() -> None:
    """An old row's ``iris`` body comes out as ``quad`` and the row is accepted."""
    row = _truth_line(json.dumps({"sim_time": 1.0, "rover": BODY, "iris": BODY}))
    assert row is not None
    assert row["quad"] == BODY
    assert "iris" not in row


def test_new_row_is_unchanged() -> None:
    """A row that already says ``quad`` keeps it, and a row without a quad is not truth."""
    row = {"sim_time": 1.0, "rover": BODY, "quad": BODY}
    assert normalize_truth_row(dict(row)) == row
    assert is_truth_row(row)
    assert not is_truth_row(normalize_truth_row({"sim_time": 1.0, "rover": BODY}))
