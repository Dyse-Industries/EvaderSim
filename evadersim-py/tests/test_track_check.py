"""Unit tests and negative controls for post-processing tracking validation."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from evader_py.scenario import Scenario
from evadersim_py import scenario_runner
from evadersim_py.evaluate import evaluate_run
from evadersim_py.scenario_orchestrator import procedure_status
from evadersim_py.track_check import evaluate_tracking, load_track_criteria

ALT_M = 20.0  # limit: 60 deg FoV in rad * 20 / 2 = 10.47 m


def _write_truth(
    path: Path, rows: list[tuple[float, tuple[float, float], tuple[float, float] | None]]
) -> Path:
    recs = [
        {
            "sim_time": t,
            "rover": {"n": r[0], "e": r[1]},
            **({"quad": {"n": q[0], "e": q[1], "d": -ALT_M}} if q is not None else {}),
        }
        for t, r, q in rows
    ]
    path.write_text("\n".join(json.dumps(r) for r in recs) + "\n", encoding="utf-8")
    return path


def test_tracking_pass_and_window_bounds(tmp_path: Path) -> None:
    """In-order waypoints <= 1 m and quad within FoV * alt / 2 pass; out-of-window excursions are ignored."""
    assert load_track_criteria() == {"waypoint_radius_m": 1.0}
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
        tmp_path / "quad.jsonl", [(10.0, (3.0, 0.0), (3.0, 10.5)), (11.0, (3.0, 4.0), (3.0, 4.0))]
    )
    r_quad = evaluate_tracking(quad, [(3.0, 0.0), (3.0, 4.0)], 10.0, 11.0)
    assert r_quad["waypoint_ok"] and not r_quad["quad_dist_ok"]
    assert r_quad["quad_max_horiz_m"] == 10.472

    no_quad = _write_truth(tmp_path / "no_quad.jsonl", [(10.0, (3.0, 0.0), None)])
    assert not evaluate_tracking(no_quad, [(3.0, 0.0)], 10.0, 11.0)["quad_dist_ok"]
    assert not evaluate_tracking(tmp_path / "missing.jsonl", [(3.0, 0.0)], 10.0, 11.0)[
        "waypoint_ok"
    ]


def test_repeated_waypoints_and_follow_window(tmp_path: Path) -> None:
    """Repeated waypoints pass in order, fail if a revisit is skipped, and quad checks start at FOLLOW."""
    asterisk = _write_truth(
        tmp_path / "asterisk.jsonl",
        [
            (10.0, (0.0, 0.0), (10.0, 10.0)),
            (11.0, (3.0, 0.0), (10.0, 10.0)),
            (12.0, (0.0, 0.0), (0.5, 0.0)),
            (13.0, (0.0, 3.0), (0.0, 2.0)),
            (14.0, (0.4, 0.0), (0.4, 1.0)),
        ],
    )
    wps = [(3.0, 0.0), (0.0, 0.0), (0.0, 3.0), (0.0, 0.0)]
    res = evaluate_tracking(asterisk, wps, 10.0, 14.0, quad_start_sim=12.0)
    assert res["waypoint_ok"] and res["quad_dist_ok"]
    assert res["closest_indices"] == [1, 2, 3, 4]

    no_follow = evaluate_tracking(asterisk, wps, 10.0, 14.0, quad_start_sim=float("inf"))
    assert no_follow["waypoint_ok"] and not no_follow["quad_dist_ok"]
    assert "quad_error" in no_follow

    skipped_return = _write_truth(
        tmp_path / "skip_return.jsonl",
        [
            (10.0, (3.0, 0.0), (3.0, 0.0)),
            (11.0, (0.0, 0.0), (0.0, 0.0)),
            (12.0, (0.0, 3.0), (0.0, 3.0)),
            (13.0, (0.0, 3.0), (0.0, 3.0)),
        ],
    )
    r_skip = evaluate_tracking(skipped_return, wps, 10.0, 13.0, quad_start_sim=10.0)
    assert not r_skip["waypoint_ok"] and r_skip["waypoints_out_of_order"]


def test_runner_is_pure_execution_and_post_evaluator_scores(
    tmp_path: Path, monkeypatch: Any
) -> None:
    """``_drive`` executes without reading truth; ``evaluate_run`` scores truth post-hoc."""
    results_dir = tmp_path / "results"
    run_dir = results_dir / "runs" / "case"
    run_dir.mkdir(parents=True)
    tru = _write_truth(
        run_dir / "truth.jsonl", [(10.0, (0.0, 0.0), (0.0, 0.0)), (11.0, (3.0, 0.5), (3.0, 11.5))]
    )
    flight = type(
        "F",
        (),
        {
            "drive_done": True,
            "drive_status": 4,
            "done": False,
            "follow_entered_sim_s": 10.0,
            "lock": type("L", (), {"losses": 0})(),
            "start_drive": lambda *_a: True,
            "drive_succeeded": lambda *_a: True,
        },
    )()
    monkeypatch.setattr(scenario_runner, "_publish_waypoints", lambda *_a: None)
    monkeypatch.setattr(scenario_runner, "wait_clock", lambda _n, pred, _l: bool(pred()))
    times = iter([10.0, 11.0])
    monkeypatch.setattr(scenario_runner, "clock_s", lambda _n, t=times: next(t))

    run: dict[str, Any] = {"disarmed": True, "follow_start_sim": 10.0}
    assert scenario_runner._drive(
        None,
        flight,
        {"n": 0.0, "e": 0.0, "yaw_deg": 0.0},
        {"trajectory": [[3.0, 0.0, 1.0]]},
        str(tru),
        run,
        check_tracking=True,
    )
    assert "tracking_check" not in run
    run["stage"] = "done"

    sc = Scenario(
        name="track",
        pose={"n": 0.0, "e": 0.0, "yaw_deg": 0.0},
        goals=(
            {"name": "follow", "timestamp": 0.0, "content": {}},
            {"name": "drive_path", "timestamp": 0.0, "content": {"trajectory": [[3.0, 0.0, 1.0]]}},
        ),
    )
    (run_dir / "scenario.json").write_text(json.dumps(sc.to_json()), encoding="utf-8")
    (run_dir / "run.json").write_text(json.dumps(run), encoding="utf-8")

    scored = evaluate_run(run_dir)
    assert scored["quad_dist_fail"] and scored["status_code"] == 3
    assert procedure_status(results_dir, "case") == 3

    custom_cfg = tmp_path / "criteria.json"
    custom_cfg.write_text(json.dumps({"track": {"waypoint_radius_m": 0.4}}), encoding="utf-8")
    assert "waypoint_fail" not in scored
    assert evaluate_run(run_dir, criteria_path=custom_cfg)["waypoint_fail"]
