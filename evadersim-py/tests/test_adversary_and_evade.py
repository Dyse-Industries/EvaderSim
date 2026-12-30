"""Unit tests and negative controls for kinematic adversaries and evade evaluation."""

from __future__ import annotations

import ast
import json
import math
import os
from pathlib import Path

import numpy as np
import pytest

from evader_py.replay.truth import load_truth
from evader_py.scenario import Scenario
from evadersim_py import cli
from evadersim_py.evaluate import evaluate_evasion, evaluate_run, load_evade_criteria
from evadersim_py.gz.adversaries import (
    AdversarySwarm,
    default_adversaries,
    pure_pursuit_lead_step,
)
from evadersim_py.gz.startup import adversary_sdf
from evadersim_py.paths import SimPaths
from evadersim_py.scenario_orchestrator import (
    build_run_header,
    build_sweep_scenarios,
    prepare_scenario,
    procedure_status,
)


def _write_truth(
    path: Path, rows: list[tuple[float, tuple[float, float], dict[str, tuple[float, float]]]]
) -> Path:
    recs = [
        {
            "sim_time": t,
            "rover": {
                "n": rn,
                "e": re,
                "d": -0.13,
                "yaw_ned": 0.0,
                "roll_enu": 0.0,
                "pitch_enu": 0.0,
            },
            "quad": {
                "n": rn,
                "e": re,
                "d": -20.0,
                "yaw_ned": 0.0,
                "roll_enu": 0.0,
                "pitch_enu": 0.0,
            },
            **{
                k: {"n": an, "e": ae, "d": 0.0, "yaw_ned": 0.0, "roll_enu": 0.0, "pitch_enu": 0.0}
                for k, (an, ae) in advs.items()
            },
        }
        for t, (rn, re), advs in rows
    ]
    path.write_text("\n".join(json.dumps(r) for r in recs) + "\n", encoding="utf-8")
    return path


def test_adversary_lead_pursuit_and_sim_time_hold() -> None:
    """Default adversaries use static SDF, lead ahead at range, converge close-in, and hold at spawn."""
    advs = default_adversaries(2)
    assert [(a["name"], a["n"], a["e"], a["speed_mps"], a["lead_time_s"]) for a in advs] == [
        ("adversary_0", -5.0, -4.0, 1.0, 0.8),
        ("adversary_1", -5.0, 4.0, 1.0, 0.8),
    ]
    sdf = adversary_sdf().read_text(encoding="utf-8")
    assert "<static>true</static>" in sdf and "<collision" not in sdf

    nx, ny, _ = pure_pursuit_lead_step(
        (0.0, 0.0), 0.0, (0.0, 10.0), (2.0, 0.0), speed_mps=1.0, lead_time_s=0.8, dt_s=1.0
    )
    assert nx > 0.14 and math.isclose(math.hypot(nx, ny), 1.0, rel_tol=1e-6)

    cx, cy, _ = pure_pursuit_lead_step(
        (-0.05, 0.0), 0.0, (0.0, 0.0), (2.0, 0.0), speed_mps=1.0, lead_time_s=0.8, dt_s=0.2
    )
    assert math.hypot(cx, cy) <= 0.11

    swarm = AdversarySwarm(default_adversaries(1))
    for t in (0.0, 15.0, 30.0):
        assert swarm.step(t, (0.0, 3.0))["adversary_0"][:2] == (-4.0, -5.0)
    moved = swarm.step(31.0, (0.0, 3.2))["adversary_0"][:2]
    assert moved[1] > -5.0 and swarm.step(31.0, (0.0, 3.5))["adversary_0"][:2] == moved


def test_evasion_pass_and_negative_controls(tmp_path: Path) -> None:
    """Excursion resets hold; continuous capture, mid-run stall, immobile rover, and missing truth fail."""
    assert load_evade_criteria()["capture_radius_m"] == 0.75

    # Excursion reset: two 1.0 s contacts separated by a 2.0 m excursion never reach 1.5 s.
    pass_tru = _write_truth(
        tmp_path / "pass.jsonl",
        [
            (10.0, (3.0, 0.0), {"adversary_0": (2.5, 0.0)}),
            (11.0, (4.0, 0.0), {"adversary_0": (3.5, 0.0)}),
            (11.5, (5.0, 0.0), {"adversary_0": (3.0, 0.0)}),
            (12.5, (6.0, 0.0), {"adversary_0": (5.5, 0.0)}),
        ],
    )
    r_pass = evaluate_evasion(pass_tru, 10.0, 12.5, adversary_names=("adversary_0",))
    assert r_pass["capture_ok"] and r_pass["stuck_ok"] and r_pass["max_capture_hold_s"] == 1.0

    # Negative controls: capture >= 1.5 s, mid-run stall >= 3.0 s, immobile rover, missing adversary.
    cap_tru = _write_truth(
        tmp_path / "cap.jsonl",
        [
            (10.0 + 0.5 * k, (3.0 + 0.5 * k, 0.0), {"adversary_0": (2.6 + 0.5 * k, 0.0)})
            for k in range(5)
        ],
    )
    assert not evaluate_evasion(cap_tru, 10.0, 12.0)["capture_ok"]

    stuck_tru = _write_truth(
        tmp_path / "stuck.jsonl",
        [
            (10.0, (3.0, 0.0), {"adversary_0": (-5.0, 0.0)}),
            (11.0, (4.0, 0.0), {"adversary_0": (-4.0, 0.0)}),
            (14.2, (4.0, 0.0), {"adversary_0": (-2.0, 0.0)}),
        ],
    )
    assert not evaluate_evasion(stuck_tru, 10.0, 14.2)["stuck_ok"]

    immobile_tru = _write_truth(
        tmp_path / "immobile.jsonl",
        [(10.0 + k, (3.0, 0.0), {"adversary_0": (-5.0, 0.0)}) for k in range(5)],
    )
    assert not evaluate_evasion(immobile_tru, 10.0, 14.0)["stuck_ok"]
    assert not evaluate_evasion(stuck_tru, 10.0, 14.2, adversary_names=("adversary_1",))[
        "capture_ok"
    ]


def test_cli_post_eval_truth_loader_and_companion_boundary(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """CLI evade/evaluate, load_truth adversary series, and companion package boundary all hold."""
    monkeypatch.setattr(os, "environ", os.environ.copy())
    results_dir = tmp_path / "results"
    compose_dir = tmp_path / "compose"
    parser = cli.build_parser()
    assert cli._VALIDATE_PROCEDURES == ("smoke", "launch", "latch", "track", "evade")
    evade_sc = cli._scenario_from_args(parser.parse_args(["validate", "evade"]), "evade")
    assert evade_sc.name == "evade" and len(evade_sc.adversaries) == 2
    hdr = build_run_header(results_dir, evade_sc, prepare_scenario(results_dir, evade_sc))
    assert hdr["goals"] == ["follow", "drive_path"]
    assert hdr["adversaries"] == [
        {"name": "adversary_0", "north": -5.0, "east": -4.0, "heading": 0.0},
        {"name": "adversary_1", "north": -5.0, "east": 4.0, "heading": 0.0},
    ]

    sweep = build_sweep_scenarios(
        parser.parse_args(
            [
                "sweep",
                "--shapes",
                "rectangle",
                "--sizes",
                "small",
                "--speeds",
                "fast",
                "--adversaries",
                "2",
            ]
        )
    )
    assert sweep[0].name == "evade" and sweep[0].case_name().endswith("-adv2")

    run_dir = results_dir / "runs" / "evade_case"
    run_dir.mkdir(parents=True)
    sc = Scenario(
        name="evade",
        pose={"n": 3.0, "e": 0.0, "yaw_deg": 0.0},
        goals=(
            {"name": "follow", "timestamp": 0.0, "content": {}},
            {"name": "drive_path", "timestamp": 0.0, "content": {"trajectory": [[5.0, 0.0, 1.0]]}},
        ),
        adversaries=default_adversaries(1),
    )
    (run_dir / "scenario.json").write_text(json.dumps(sc.to_json()), encoding="utf-8")
    (run_dir / "run.json").write_text(
        json.dumps(
            {
                "stage": "done",
                "disarmed": True,
                "follow_start_sim": 10.0,
                "drive_start_sim": 10.0,
                "drive_end_sim": 12.0,
            }
        ),
        encoding="utf-8",
    )
    tru = _write_truth(
        run_dir / "truth.jsonl",
        [
            (10.0 + 0.5 * k, (3.0 + 0.5 * k, 0.0), {"adversary_0": (2.7 + 0.5 * k, 0.0)})
            for k in range(5)
        ],
    )
    assert "adversary_0_pos" in load_truth(tru)
    np.testing.assert_allclose(load_truth(tru)["adversary_0_pos"][0], [0.0, 2.7, 0.0])

    scored = evaluate_run(run_dir)
    assert scored["capture_fail"] and procedure_status(results_dir, "evade_case") == 3
    (results_dir / ".last_run").write_text("EVADER_RUN_ID=evade_case\n", encoding="utf-8")
    paths = SimPaths(compose_dir=compose_dir, results_dir=results_dir, repo_root=tmp_path)
    with pytest.raises(SystemExit) as exc:
        cli._cmd_evaluate(paths, parser.parse_args(["evaluate"]))
    assert exc.value.code == 3

    repo_root = Path(__file__).resolve().parents[2]
    for rel_root in ("ros/src", "evader-py/src"):
        for py_file in (repo_root / rel_root).rglob("*.py"):
            for node in ast.walk(ast.parse(py_file.read_text(encoding="utf-8"))):
                mods = (
                    [a.name for a in node.names]
                    if isinstance(node, ast.Import)
                    else ([node.module] if isinstance(node, ast.ImportFrom) and node.module else [])
                )
                assert all(not m.startswith("evadersim_py") for m in mods), str(py_file)
