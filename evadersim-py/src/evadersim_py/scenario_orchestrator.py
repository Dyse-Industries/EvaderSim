"""Host-side SITL scenario runner and compose orchestration."""

from __future__ import annotations

import argparse
import json
import os
import random
import subprocess
import sys
import uuid
from collections.abc import Callable
from pathlib import Path
from typing import Any

from evader_py.scenario import (
    SWEEP_ROVER_MODELS,
    SWEEP_WORLDS,
    Scenario,
)
from evadersim_py.paths import (
    BAG_DIR,
    CONTAINER_ASSETS,
    PROC_ID,
    QUAD_MODEL,
    RECORD,
    ROVER_EAST,
    ROVER_HEADING,
    ROVER_MODEL,
    ROVER_NORTH,
    RUN_ID,
    WORLD_FILE,
    WORLD_LIGHTING,
    WORLD_NAME,
    run_directory,
)

# Prefixed names this process used to write. A later prepare drops them.
_RETIRED_ENV = (
    "EVADER_ORCHESTRATOR_QUAD_ALT_M",
    "EVADER_ORCHESTRATOR_QUAD_ALT_COAST_M",
    "EVADER_ORCHESTRATOR_FOLLOW_DURATION_S",
    "EVADER_ORCHESTRATOR_FPV_RELIABLE",
    "EVADER_ORCHESTRATOR_SWEEP_SHAPE",
    "EVADER_ORCHESTRATOR_SWEEP_SIZE_M",
    "EVADER_ORCHESTRATOR_SWEEP_SPEED_MPS",
    "EVADER_ORCHESTRATOR_SWEEP_SEED",
)

_LEAKED_ENV = (
    "CASE",
    "TEST",
    "RUN",
    "STAMP",
    "WORLD_FILE",
    "WORLD_NAME",
    "WORLD_LIGHTING",
    "ROVER_NORTH",
    "ROVER_EAST",
    "ROVER_HEADING",
    "ROVER_MODEL",
    "QUAD_MODEL",
    "QUAD_ALT_M",
    "QUAD_ALT_COAST_M",
    "RECORD",
    "FOLLOW_DURATION_S",
    "FPV_RELIABLE",
    "BAG_DIR",
    "SWEEP_SHAPE",
    "SWEEP_SIZE_M",
    "SWEEP_SPEED_MPS",
    "SWEEP_SEED",
)

DEFAULT_WORLDS_DIR = f"{CONTAINER_ASSETS}/worlds"


def _world_file(world: str) -> str:
    if not world:
        return ""
    if "/" in world or world.endswith(".sdf"):
        return world
    return f"{DEFAULT_WORLDS_DIR}/{world}.sdf"


def _world_name(world: str) -> str:
    return Path(world).stem if world else ""


def _drive_path(scenario: Scenario) -> dict[str, Any]:
    """Content of the scenario's drive_path goal, or an empty dict."""
    for goal in scenario.goals:
        if goal["name"] == "drive_path":
            return dict(goal.get("content") or {})
    return {}


def save_last_run(sim_dir: Path) -> None:
    """Write ``results/.last_run`` from the run id and the procedure id."""
    run_id = os.environ[RUN_ID]
    proc = os.environ.get(PROC_ID, "")
    (sim_dir / "results" / ".last_run").write_text(
        f"{RUN_ID}={run_id}\n{PROC_ID}={proc}\n",
        encoding="utf-8",
    )


def prepare_scenario(sim_dir: Path, scenario: Scenario) -> dict[str, str]:
    """Export compose env from ``scenario``, write ``scenario.json``, and save ``.last_run``."""
    if not scenario.name.strip():
        raise ValueError("scenario name is empty")

    north = f"{float(scenario.pose.get('n', 3.0)):g}"
    east = f"{float(scenario.pose.get('e', 0.0)):g}"
    heading = f"{float(scenario.pose.get('yaw_deg', 0.0)):g}"

    world_name = _world_name(scenario.world)
    world_file = _world_file(scenario.world)
    run_id = uuid.uuid4().hex
    for key in (*_LEAKED_ENV, *_RETIRED_ENV):
        os.environ.pop(key, None)

    env = {
        RUN_ID: run_id,
        PROC_ID: scenario.name,
        WORLD_FILE: world_file,
        WORLD_NAME: world_name,
        ROVER_NORTH: north,
        ROVER_EAST: east,
        ROVER_HEADING: heading,
        ROVER_MODEL: scenario.rover,
        QUAD_MODEL: "evadersim_quad",
        RECORD: "true",
        BAG_DIR: f"/sim/results/runs/{run_id}",
    }
    os.environ.update(env)

    if scenario.lighting:
        os.environ[WORLD_LIGHTING] = scenario.lighting
        env[WORLD_LIGHTING] = scenario.lighting
    else:
        os.environ.pop(WORLD_LIGHTING, None)

    run_dir = run_directory(sim_dir / "results", run_id)
    run_dir.mkdir(parents=True, exist_ok=True)
    (run_dir / "scenario.json").write_text(
        json.dumps(scenario.to_json(), indent=2) + "\n", encoding="utf-8"
    )
    save_last_run(sim_dir)
    return env


_FAIL_FLAGS = (
    "rtf_fail",
    "lock_fail",
    "waypoint_fail",
    "quad_dist_fail",
    "capture_fail",
    "stuck_fail",
)
_TEST_BUILD_SERVICES = ("sim", "companion")


def run_status_code(run: dict[str, Any]) -> int:
    """Logical status (0 or 3) from a ``run.json`` dict's failure flags and stage."""
    if any(run.get(flag) for flag in _FAIL_FLAGS):
        return 3
    if "disarmed" in run and not run["disarmed"]:
        return 3
    return 0 if _run_stage(run) == "done" else 3


def procedure_status(sim_dir: Path, run_id: str | None = None) -> int:
    """Logical status from ``results/runs/<id>/run.json``, or 3 when missing."""
    rid = run_id if run_id is not None else os.environ.get(RUN_ID, "")
    try:
        run_path = run_directory(sim_dir / "results", rid) / "run.json"
    except ValueError:
        return 3
    if not run_path.is_file():
        return 3
    try:
        data = json.loads(run_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return 3
    if "status_code" in data:
        try:
            return int(data["status_code"])
        except (TypeError, ValueError):
            return 3
    return run_status_code(data)


def _run_stage(run: dict[str, Any]) -> Any:
    """Procedure stage last entered. Older runs recorded this as ``step``."""
    if "stage" in run:
        return run.get("stage")
    return run.get("step")


def _verdict_kind(status: int, run: dict[str, Any] | None, compose_code: int) -> str:
    """PASS, FAIL when a check did not pass, ERROR when the run did not finish one.

    An ``error`` field, a missing ``run.json``, or a compose exit after the
    checks passed is an error. A recorded stop is a failed check.
    """
    if status == 0:
        return "PASS"
    if run is None or run.get("error"):
        return "ERROR"
    if compose_code and run.get("status_code") == 0:
        return "ERROR"
    return "FAIL"


def build_verdict(
    test: str,
    status: int,
    run: dict[str, Any] | None,
    rel: str,
    *,
    compose_code: int = 0,
) -> dict[str, Any]:
    """Build the procedure verdict dict printed after compose releases the terminal."""
    out: dict[str, Any] = {"verdict": _verdict_kind(status, run, compose_code), "test": test}
    if not run:
        out["error"] = "run.json missing"
        out["status_code"] = status
    else:
        stage = _run_stage(run)
        if run.get("stopped_at"):
            out["stopped_at"] = run["stopped_at"]
        if stage and stage != run.get("stopped_at"):
            out["stage"] = stage
        if run.get("error"):
            out["error"] = run["error"]
        out["status_code"] = run.get("status_code", status)
    if compose_code:
        out["compose_exit"] = compose_code
    out["run"] = rel
    return out


def format_verdict(
    test: str,
    status: int,
    run: dict[str, Any] | None,
    rel: str,
    *,
    compose_code: int = 0,
) -> str:
    """The procedure result, printed after compose releases the terminal."""
    return (
        json.dumps(build_verdict(test, status, run, rel, compose_code=compose_code), indent=2)
        + "\n"
    )


def _load_run(path: Path) -> dict[str, Any] | None:
    if not path.is_file():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None
    return data if isinstance(data, dict) else None


def scan_finished_runs(sim_dir: Path) -> None:
    """Write one replay file per closed bag under ``results/runs``. A failure is logged."""
    try:
        from evader_py.replay.store import ReplayStore
        from evadersim_py.extract import scan_runs

        written = scan_runs(
            sim_dir / "results" / "runs", ReplayStore(sim_dir / "results" / "replay"), False
        )
    except Exception as exc:
        sys.stderr.write(f"extract: skipped ({exc})\n")
        return
    sys.stdout.write(f"extract: {len(written)} run(s)\n")


def _drive_check_dir(sim_dir: Path, env: dict[str, str]) -> Path:
    return run_directory(sim_dir / "results", env[RUN_ID])


def refuse_inadmissible_drive(
    sim_dir: Path,
    scenario: Scenario,
    env: dict[str, str],
    *,
    on_verdict: Callable[[dict[str, Any]], None] | None = None,
) -> int | None:
    """Write ``drive_check.json``. Return 3 and skip compose when a drive cannot be played.

    None means every ``drive_path`` is a scenario path and compose may start.
    """
    from evadersim_py.drive_check import scenario_drive_faults, schedule_basis

    faults = scenario_drive_faults(scenario)
    basis = schedule_basis(scenario.rover)
    run_dir = _drive_check_dir(sim_dir, env)
    run_dir.mkdir(parents=True, exist_ok=True)
    (run_dir / "drive_check.json").write_text(
        json.dumps({"faults": faults, **basis}, indent=2) + "\n", encoding="utf-8"
    )
    if not faults:
        return None
    run = {
        "stage": "drive_admissibility",
        "stopped_at": "drive_admissibility",
        "status_code": 3,
        "error": faults[0],
        "admissibility": faults,
        **basis,
    }
    run_path = run_dir / "run.json"
    run_path.write_text(json.dumps(run, indent=2) + "\n", encoding="utf-8")
    rel = run_path.relative_to(sim_dir)
    verdict = build_verdict(env[PROC_ID], 3, run, str(rel))
    if on_verdict is not None:
        on_verdict(verdict)
    sys.stdout.write("\n" + json.dumps(verdict, indent=2) + "\n")
    sys.stdout.flush()
    return 3


def build_test_images(sim_dir: Path, *, no_cache: bool = False) -> None:
    """Build the distinct images needed by the test profile (``sim`` and ``companion``)."""
    build = ["docker", "compose", "-p", "sim", "--profile", "test", "build"]
    if no_cache:
        build.append("--no-cache")
    for svc in _TEST_BUILD_SERVICES:
        subprocess.run([*build, svc], cwd=sim_dir, check=True)


def build_run_header(sim_dir: Path, scenario: Scenario, env: dict[str, str]) -> dict[str, Any]:
    """Build the run summary header printed before compose starts."""
    goals = [
        f"{g['name']}@{t:g}s" if (t := float(g.get("timestamp") or 0.0)) > 0.0 else str(g["name"])
        for g in scenario.goals
        if g.get("name")
    ]
    header: dict[str, Any] = {
        "test": env[PROC_ID],
        "run_id": env[RUN_ID],
        "world": env[WORLD_NAME],
        "rover": {
            "north": env[ROVER_NORTH],
            "east": env[ROVER_EAST],
            "heading": env[ROVER_HEADING],
            "model": env[ROVER_MODEL],
        },
        "goals": goals,
        "logs": f"{run_directory(sim_dir / 'results', env[RUN_ID]).relative_to(sim_dir)}/",
    }
    path = _drive_path(scenario)
    if "shape" in path:
        header["path"] = {
            "shape": path["shape"],
            "size_m": path.get("size_m"),
            "speed_mps": path.get("speed_mps"),
            "seed": path.get("seed", 0),
            "case": scenario.case_name(),
        }
    if scenario.adversaries:
        header["adversaries"] = [
            {
                "name": str(a.get("name") or f"adversary_{i}"),
                "north": float(a.get("n", -5.0)),
                "east": float(a.get("e", -4.0)),
                "heading": float(a.get("yaw_deg", 0.0)),
            }
            for i, a in enumerate(scenario.adversaries)
        ]
    return header


def run_test(
    sim_dir: Path,
    scenario: Scenario,
    no_cache: bool = False,
    *,
    build_images: bool = True,
    on_verdict: Callable[[dict[str, Any]], None] | None = None,
) -> int:
    """Build (``--no-cache`` when asked), run one compose test scenario, and return its status.

    An inadmissible ``drive_path`` is failed here, before compose starts.
    Analysis runs from ``evadersim stop``. Replay files are written by a scan, not here.
    """
    env = prepare_scenario(sim_dir, scenario)
    refused = refuse_inadmissible_drive(sim_dir, scenario, env, on_verdict=on_verdict)
    if refused is not None:
        return refused

    sys.stdout.write(json.dumps(build_run_header(sim_dir, scenario, env), indent=2) + "\n")

    if build_images:
        build_test_images(sim_dir, no_cache=no_cache)

    up = subprocess.Popen(
        [
            "docker",
            "compose",
            "-p",
            "sim",
            "--profile",
            "test",
            "up",
            "--abort-on-container-exit",
            "--exit-code-from",
            "test",
            "--attach",
            "test",
            "--quiet-pull",
        ],
        cwd=sim_dir,
    )
    interrupted = False
    try:
        up.wait()
    except KeyboardInterrupt:
        # compose got the same Ctrl-C and is stopping the containers (bags close);
        # wait for it instead of killing it. A second Ctrl-C forces compose to stop.
        interrupted = True
        sys.stderr.write("test: Ctrl-C, stopping the stack (Ctrl-C again to force)\n")
        up.wait()
    finally:
        subprocess.run(
            ["docker", "compose", "-p", "sim", "--profile", "test", "down"],
            cwd=sim_dir,
            check=False,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
    if interrupted:
        raise KeyboardInterrupt
    run_dir = run_directory(sim_dir / "results", env[RUN_ID])
    run_path = run_dir / "run.json"
    if run_path.is_file():
        from evadersim_py.evaluate import evaluate_run

        evaluate_run(run_dir)
    status = procedure_status(sim_dir, env[RUN_ID])
    compose_code = int(up.returncode or 0)
    if compose_code != 0:
        status = status or compose_code
    rel = run_path.relative_to(sim_dir)
    verdict = build_verdict(
        env[PROC_ID],
        status,
        _load_run(run_path),
        str(rel),
        compose_code=compose_code,
    )
    if on_verdict is not None:
        on_verdict(verdict)
    sys.stdout.write("\n" + json.dumps(verdict, indent=2) + "\n")
    sys.stdout.flush()
    return status


def build_sweep_scenarios(ns: argparse.Namespace) -> list[Scenario]:
    """Build the ordered (or shuffled) list of sweep Scenarios from parsed args."""
    rovers = (
        ["evadersim_rover_heavy"]
        if ns.heavy
        else (
            [ns.rover_model]
            if ns.rover_model
            else (list(SWEEP_ROVER_MODELS) if ns.overnight else list(ns.rover_models))
        )
    )
    worlds = (
        ["offroad_drive"]
        if ns.off_road
        else (
            [Path(ns.world).stem]
            if ns.world
            else (list(SWEEP_WORLDS) if ns.overnight else list(ns.worlds))
        )
    )
    lights = (
        [ns.lighting] if ns.lighting is not None else (list(ns.lightings) if ns.lightings else [""])
    )

    from evadersim_py.gz.adversaries import default_adversaries

    adv_count = int(getattr(ns, "adversaries", 0) or 0)
    scenarios = list(
        Scenario.sweep_walr(
            rovers,
            worlds,
            lights,
            shapes=ns.shapes,
            sizes=ns.sizes,
            speeds=ns.speeds,
            seeds=ns.seeds,
            adversaries=default_adversaries(adv_count),
        )
    )
    if ns.shuffle:
        random.Random(ns.shuffle_seed).shuffle(scenarios)
    return scenarios


def run_sweep(
    sim_dir: Path,
    scenarios: list[Scenario],
    *,
    dry_run: bool = False,
) -> int:
    """Run a sequence of sweep scenarios and write ``sweep.status``."""
    import logging

    from evadersim_py.drive_check import scenario_drive_faults

    log = logging.getLogger(__name__)
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    rovers = list(dict.fromkeys(s.rover for s in scenarios))
    worlds = list(dict.fromkeys(_world_name(s.world) for s in scenarios))
    n = len(scenarios)
    status_path = sim_dir / "results" / "sweep.status"
    status_path.parent.mkdir(parents=True, exist_ok=True)
    status_path.write_text(
        f"0/{n} start rover_models={','.join(rovers)} worlds={','.join(worlds)}\n", encoding="utf-8"
    )

    def append(line: str) -> None:
        with status_path.open("a", encoding="utf-8") as fh:
            fh.write(line + "\n")

    if not dry_run:
        build_test_images(sim_dir)
    failed: list[tuple[str, int]] = []
    for i, sc in enumerate(scenarios, start=1):
        label = sc.case_name()
        append(f"{i}/{n} running {label} ({n - i} left)")
        log.info("sweep [%d/%d] %s  (%d left)", i, n, label, n - i)
        if dry_run:
            faults = scenario_drive_faults(sc)
            if faults:
                failed.append((label, 3))
                append(f"{i}/{n} inadmissible {label}: {faults[0]}")
            else:
                append(f"{i}/{n} dry-run {label}")
            continue
        code = run_test(sim_dir, sc, build_images=False)
        if code != 0:
            failed.append((sc.case_name(), code))
            append(f"{i}/{n} failed {label} status_code={code}")
        else:
            append(f"{i}/{n} ok {label}")

    if not dry_run:
        scan_finished_runs(sim_dir)
    case_status = 1 if failed else 0
    summary = f"{len(failed)} failed" if failed else "all passed"
    append(f"{n}/{n} done ({summary})" if failed else f"{n}/{n} done")
    return case_status
