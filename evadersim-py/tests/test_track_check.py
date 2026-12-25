"""Unit tests and negative controls for truth-based tracking validation."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from evadersim_py import scenario_runner
from evadersim_py.scenario_orchestrator import procedure_status
from evadersim_py.track_check import evaluate_tracking


def _write_truth(
    path: Path, rows: list[tuple[float, tuple[float, float], tuple[float, float] | None]]
) -> Path:
    recs = [
        {
            "sim_time": t,
            "rover": {"n": r[0], "e": r[1]},
            **({"quad": {"n": q[0], "e": q[1]}} if q is not None else {}),
        }
        for t, r, q in rows
    ]
    path.write_text("\n".join(json.dumps(r) for r in recs) + "\n", encoding="utf-8")
    return path


def test_tracking_pass_and_window_bounds(tmp_path: Path) -> None:
    """In-order waypoints <= 1 m and quad <= 2 m pass; out-of-window excursions are ignored."""
    tru = _write_truth(
        tmp_path / "truth.jsonl",
        [
            (5.0, (0.0, 0.0), (10.0, 10.0)),
            (10.0, (0.0, 0.0), (0.5, 0.0)),
            (11.0, (3.2, 0.4), (4.0, 0.4)),
            (12.0, (3.0, 4.3), (3.0, 2.5)),
            (20.0, (3.0, 4.3), (20.0, 0.0)),
        ],
    )
    res = evaluate_tracking(tru, [(3.0, 0.0), (3.0, 4.0)], 10.0, 12.0)
    assert res["waypoint_ok"] and res["quad_dist_ok"]
    assert res["closest_indices"] == [1, 2]
    assert res["max_quad_rover_horiz_m"] <= 2.0


def test_negative_controls(tmp_path: Path) -> None:
    """Waypoint miss, out-of-order visits, quad excursion, and missing truth all fail."""
    miss = _write_truth(
        tmp_path / "miss.jsonl", [(10.0, (3.0, 0.0), (3.0, 0.0)), (11.0, (3.0, 2.5), (3.0, 2.5))]
    )
    r_miss = evaluate_tracking(miss, [(3.0, 0.0), (3.0, 4.0)], 10.0, 11.0)
    assert not r_miss["waypoint_ok"] and r_miss["waypoints_missed"] == [1]

    ooo = _write_truth(
        tmp_path / "ooo.jsonl", [(10.0, (3.0, 4.0), (3.0, 4.0)), (11.0, (3.0, 0.0), (3.0, 0.0))]
    )
    r_ooo = evaluate_tracking(ooo, [(3.0, 0.0), (3.0, 4.0)], 10.0, 11.0)
    assert not r_ooo["waypoint_ok"] and r_ooo["waypoints_out_of_order"]

    quad = _write_truth(
        tmp_path / "quad.jsonl", [(10.0, (3.0, 0.0), (3.0, 2.1)), (11.0, (3.0, 4.0), (3.0, 4.0))]
    )
    r_quad = evaluate_tracking(quad, [(3.0, 0.0), (3.0, 4.0)], 10.0, 11.0)
    assert r_quad["waypoint_ok"] and not r_quad["quad_dist_ok"]

    no_quad = _write_truth(tmp_path / "no_quad.jsonl", [(10.0, (3.0, 0.0), None)])
    assert not evaluate_tracking(no_quad, [(3.0, 0.0)], 10.0, 11.0)["quad_dist_ok"]
    assert not evaluate_tracking(tmp_path / "missing.jsonl", [(3.0, 0.0)], 10.0, 11.0)[
        "waypoint_ok"
    ]


def test_runner_and_orchestrator_fail_flags(tmp_path: Path, monkeypatch: Any) -> None:
    """``_drive`` enforces tracking only when ``check_tracking=True``; orchestrator reads flags."""
    tru = _write_truth(
        tmp_path / "truth.jsonl", [(10.0, (0.0, 0.0), (0.0, 0.0)), (11.0, (3.0, 0.0), (3.0, 3.0))]
    )
    flight = type(
        "F",
        (),
        {
            "drive_done": True,
            "drive_status": 4,
            "done": False,
            "lock": type("L", (), {"losses": 0})(),
            "start_drive": lambda *_a: True,
            "drive_succeeded": lambda *_a: True,
        },
    )()
    monkeypatch.setattr(scenario_runner, "_publish_waypoints", lambda *_a: None)
    monkeypatch.setattr(scenario_runner, "wait_clock", lambda _n, pred, _l: bool(pred()))

    for enabled, expect_ok in ((True, False), (False, True)):
        states = iter([(10.0, 0.0, 0.0, 0.0, 0.0), (11.0, 3.0, 0.0, 0.0, 0.0)])
        monkeypatch.setattr(scenario_runner, "rover_state", lambda _t, s=states: next(s))
        run: dict[str, Any] = {}
        ok = scenario_runner._drive(
            None,
            flight,
            {"n": 0.0, "e": 0.0, "yaw_deg": 0.0},
            {"trajectory": [[3.0, 0.0, 1.0]]},
            str(tru),
            run,
            check_tracking=enabled,
        )
        assert ok is expect_ok
        assert ("tracking_check" in run) is enabled
        if enabled:
            assert run["quad_dist_fail"] and scenario_runner._status_code(run) == 3

    run_dir = tmp_path / "results" / "runs" / "case"
    run_dir.mkdir(parents=True)
    for flag in ("waypoint_fail", "quad_dist_fail"):
        (run_dir / "run.json").write_text(json.dumps({"stage": "done", flag: True}) + "\n")
        assert procedure_status(tmp_path, "case") == 3
