"""Host-side SITL scenario runner and compose orchestration."""

from __future__ import annotations

import argparse
import json
import os
import random
import subprocess
import sys
import uuid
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
    FOLLOW_DURATION_S,
    FPV_RELIABLE,
    PROC_ID,
    QUAD_ALT_COAST_M,
    QUAD_ALT_M,
    QUAD_MODEL,
    RECORD,
    ROVER_EAST,
    ROVER_HEADING,
    ROVER_MODEL,
    ROVER_NORTH,
    RUN_ID,
    SWEEP_SEED,
    SWEEP_SHAPE,
    SWEEP_SIZE_M,
    SWEEP_SPEED_MPS,
    WORLD_FILE,
    WORLD_LIGHTING,
    WORLD_NAME,
    run_directory,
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

# Results as the analysis container sees them (sim/results is mounted at /sim/results).
ANALYSIS_ROOT = "/sim/results/analysis"

_COMPOSE_RUN = (
    "docker",
    "compose",
    "-p",
    "sim",
    "--profile",
    "analyze",
    "run",
    "--rm",
    "--no-deps",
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


def save_last_run(sim_dir: Path) -> None:
    """Write ``results/.last_run`` from the run id and the procedure id."""
    run_id = os.environ[RUN_ID]
    proc = os.environ.get(PROC_ID, "")
    (sim_dir / "results" / ".last_run").write_text(
        f"{RUN_ID}={run_id}\n{PROC_ID}={proc}\n",
        encoding="utf-8",
    )


def load_last_run(sim_dir: Path) -> bool:
    """Load ``results/.last_run`` into the environment. Returns False when missing."""
    last_run = sim_dir / "results" / ".last_run"
    if not last_run.is_file():
        return False
    for line in last_run.read_text(encoding="utf-8").splitlines():
        if "=" in line:
            key, val = line.split("=", 1)
            os.environ[key.strip()] = val.strip()
    return True


def prepare_scenario(sim_dir: Path, scenario: Scenario) -> dict[str, str]:
    """Export compose env from ``scenario``, write ``scenario.json``, and save ``.last_run``."""
    if scenario.name not in ("sim", "smoke", "launch", "latch", "track"):
        raise ValueError(f"unknown scenario {scenario.name!r}")

    north = f"{float(scenario.pose.get('n', 3.0)):g}"
    east = f"{float(scenario.pose.get('e', 0.0)):g}"
    heading = f"{float(scenario.pose.get('yaw_deg', 0.0)):g}"

    path_params: dict[str, Any] = {}
    for goal in scenario.goals:
        if goal["name"] == "drive_path":
            path_params = dict(goal.get("content", {}))

    world_name = _world_name(scenario.world)
    world_file = _world_file(scenario.world)
    run_id = uuid.uuid4().hex
    proc = scenario.name or "track"
    follow_s = os.environ.get(FOLLOW_DURATION_S, "3600.0")
    quad_model = os.environ.get(QUAD_MODEL, "evadersim_quad")
    for key in _LEAKED_ENV:
        os.environ.pop(key, None)

    env = {
        RUN_ID: run_id,
        PROC_ID: proc,
        WORLD_FILE: world_file,
        WORLD_NAME: world_name,
        ROVER_NORTH: north,
        ROVER_EAST: east,
        ROVER_HEADING: heading,
        ROVER_MODEL: scenario.rover,
        QUAD_MODEL: quad_model,
        RECORD: "true",
        FOLLOW_DURATION_S: follow_s,
        FPV_RELIABLE: "true" if proc == "sim" else "false",
        BAG_DIR: f"/sim/results/runs/{run_id}",
    }
    os.environ.update(env)

    track_alt = str(scenario.quad_alt_setpoint_track) if scenario.quad_alt_setpoint_track else ""
    coast_alt = str(scenario.quad_alt_setpoint_coast) if scenario.quad_alt_setpoint_coast else ""
    for env_key, value in (
        (QUAD_ALT_M, track_alt),
        (QUAD_ALT_COAST_M, coast_alt),
        (WORLD_LIGHTING, scenario.lighting),
    ):
        if value:
            os.environ[env_key] = value
            env[env_key] = value
        else:
            os.environ.pop(env_key, None)

    if path_params and "shape" in path_params:
        sweep_env = {
            SWEEP_SHAPE: str(path_params["shape"]),
            SWEEP_SIZE_M: str(path_params["size_m"]),
            SWEEP_SPEED_MPS: str(path_params["speed_mps"]),
            SWEEP_SEED: str(path_params.get("seed", 0)),
        }
        os.environ.update(sweep_env)
        env.update(sweep_env)
    else:
        for key in (SWEEP_SHAPE, SWEEP_SIZE_M, SWEEP_SPEED_MPS, SWEEP_SEED):
            os.environ.pop(key, None)

    run_dir = run_directory(sim_dir / "results", run_id)
    run_dir.mkdir(parents=True, exist_ok=True)
    (run_dir / "scenario.json").write_text(
        json.dumps(scenario.to_json(), indent=2) + "\n", encoding="utf-8"
    )
    save_last_run(sim_dir)
    return env


def write_env_manifest(sim_dir: Path) -> None:
    """Record env/sw identity beside the run (best-effort)."""
    repo_root = sim_dir.parent
    out_path = run_directory(sim_dir / "results", os.environ[RUN_ID]) / "env_manifest.json"
    try:
        from evader_py.host.manifest import collect_env_sw

        digests: dict[str, str] = {}
        for img in ("evader:ros", "evader:gazebo", "evader:py"):
            proc = subprocess.run(
                ["docker", "image", "inspect", "--format", "{{.Id}}", img],
                check=False,
                capture_output=True,
                text=True,
            )
            if proc.returncode == 0 and proc.stdout.strip():
                digests[img] = proc.stdout.strip()
        payload = collect_env_sw(
            repo_root,
            world_file=os.environ.get(WORLD_FILE, ""),
            image_digests=digests,
            rover_model=os.environ.get(ROVER_MODEL, "evadersim_rover"),
        )
        out_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    except Exception as exc:
        sys.stderr.write(f"env_manifest: skipped ({exc})\n")


def run_evader(sim_dir: Path, *args: str) -> int:
    """Run evader-py's ``evader`` command in the analysis container; returns its exit code."""
    if (
        subprocess.run(
            ["docker", "image", "inspect", "evader:py"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        ).returncode
        != 0
    ):
        subprocess.run(
            ["docker", "compose", "-p", "sim", "--profile", "analyze", "build", "analyze"],
            cwd=sim_dir,
            check=False,
            stdout=subprocess.DEVNULL,
        )
    return subprocess.run([*_COMPOSE_RUN, "analyze", *args], cwd=sim_dir, check=False).returncode


def analyze_last_run(sim_dir: Path) -> int:
    """``evader analyze`` on ``results/.last_run``; non-zero only with EVADER_ANALYSIS_STRICT=1."""
    if os.environ.get("EVADER_SKIP_ANALYSIS", "0") in ("1", "true"):
        sys.stdout.write("analysis: skipped (EVADER_SKIP_ANALYSIS)\n")
        return 0
    if not load_last_run(sim_dir):
        sys.stderr.write("analysis: no results/.last_run; skipped\n")
        return 0
    run_id = os.environ.get(RUN_ID, "")
    if not run_id:
        sys.stderr.write(f"analysis: results/.last_run has no {RUN_ID}; skipped\n")
        return 0
    status = run_evader(
        sim_dir,
        "analyze",
        "--root",
        ANALYSIS_ROOT,
        "--run",
        f"/sim/results/runs/{run_id}",
        "--stamp",
        run_id,
        "--params",
        "/opt/sim.yaml",
    )
    if status != 0:
        sys.stderr.write(f"analysis: evader analyze exited {status}\n")
        if os.environ.get("EVADER_ANALYSIS_STRICT", "0") == "1":
            return status
    return 0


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
    if data.get("rtf_fail") or data.get("lock_fail"):
        return 3
    return 0 if _run_stage(data) == "done" else 3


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


def format_verdict(
    test: str,
    status: int,
    run: dict[str, Any] | None,
    rel: str,
    *,
    compose_code: int = 0,
) -> str:
    """The procedure result, printed after compose releases the terminal."""
    fields = [f"verdict: {_verdict_kind(status, run, compose_code)}", test]
    if not run:
        fields.append("run.json missing")
        fields.append(f"status_code={status}")
    else:
        stopped = run.get("stopped_at")
        stage = _run_stage(run)
        if stopped:
            fields.append(f"stopped_at={stopped}")
        if stage and stage != stopped:
            fields.append(f"stage={stage}")
        if run.get("error"):
            fields.append(f"error={run['error']}")
        fields.append(f"status_code={run.get('status_code', status)}")
    if compose_code:
        fields.append(f"compose_exit={compose_code}")
    return "  ".join(str(part) for part in fields) + f"\n  {rel}\n"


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
            sim_dir / "results" / "runs", ReplayStore(sim_dir / "results" / "replay")
        )
    except Exception as exc:
        sys.stderr.write(f"extract: skipped ({exc})\n")
        return
    sys.stdout.write(f"extract: {len(written)} run(s)\n")


def _drive_check_dir(sim_dir: Path, env: dict[str, str]) -> Path:
    return run_directory(sim_dir / "results", env[RUN_ID])


def refuse_inadmissible_drive(sim_dir: Path, scenario: Scenario, env: dict[str, str]) -> int | None:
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
    sys.stdout.write("\n" + format_verdict(env[PROC_ID], 3, run, str(rel)))
    sys.stdout.flush()
    return 3


def run_test(sim_dir: Path, scenario: Scenario) -> int:
    """Build (unless skipped), run one compose test scenario, and return ``run.json`` status.

    An inadmissible ``drive_path`` is failed here, before compose starts.
    Analysis runs from ``evadersim stop``. Replay files are written by a scan, not here.
    """
    env = prepare_scenario(sim_dir, scenario)
    refused = refuse_inadmissible_drive(sim_dir, scenario, env)
    if refused is not None:
        return refused
    write_env_manifest(sim_dir)

    sys.stdout.write(
        json.dumps(
            {
                "test": env[PROC_ID],
                "run_id": env[RUN_ID],
                "world": env[WORLD_NAME],
                "rover": {
                    "north": env[ROVER_NORTH],
                    "east": env[ROVER_EAST],
                    "heading": env[ROVER_HEADING],
                    "model": env[ROVER_MODEL],
                },
            },
            indent=2,
        )
        + "\n"
    )
    if env.get(SWEEP_SHAPE):
        sys.stdout.write(
            f"    path: shape={env[SWEEP_SHAPE]} size_m={env[SWEEP_SIZE_M]} "
            f"speed_mps={env[SWEEP_SPEED_MPS]} seed={env[SWEEP_SEED]} "
            f"case={scenario.case_name()}\n"
        )
    sys.stdout.write(f"    logs: sim/results/runs/{env[RUN_ID]}/\n")

    if os.environ.get("EVADER_SKIP_BUILD", "0") not in ("1", "true"):
        for svc in ("sim", "companion", "test"):
            subprocess.run(
                ["docker", "compose", "-p", "sim", "--profile", "test", "build", svc],
                cwd=sim_dir,
                check=True,
            )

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
    status = procedure_status(sim_dir, env[RUN_ID])
    compose_code = int(up.returncode or 0)
    if compose_code != 0:
        status = status or compose_code
    run_path = run_directory(sim_dir / "results", env[RUN_ID]) / "run.json"
    rel = run_path.relative_to(sim_dir)
    sys.stdout.write(
        "\n"
        + format_verdict(
            env[PROC_ID],
            status,
            _load_run(run_path),
            str(rel),
            compose_code=compose_code,
        )
    )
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
    if ns.alt is not None:
        alt_setpoints = [tuple(ns.alt)]
    elif ns.alts:
        alt_setpoints = [(float(alt), float(alt)) for alt in ns.alts]
    else:
        alt_setpoints = None
    lights = (
        [ns.lighting] if ns.lighting is not None else (list(ns.lightings) if ns.lightings else [""])
    )

    scenarios = list(
        Scenario.sweep_walr(
            rovers,
            worlds,
            lights,
            alt_setpoints,
            shapes=ns.shapes,
            sizes=ns.sizes,
            speeds=ns.speeds,
            seeds=ns.seeds,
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
    no_score: bool = False,
) -> int:
    """Run a sequence of sweep scenarios, write ``sweep.status``, and optionally score."""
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
        code = run_test(sim_dir, sc)
        if code != 0:
            failed.append((sc.case_name(), code))
            append(f"{i}/{n} failed {label} status_code={code}")
        else:
            append(f"{i}/{n} ok {label}")

    if not dry_run:
        scan_finished_runs(sim_dir)
    case_status = 1 if failed else 0
    summary = f"{len(failed)} failed" if failed else "all passed"
    if dry_run:
        append(f"{n}/{n} done ({summary})" if failed else f"{n}/{n} done")
        return case_status
    if no_score:
        append(f"{n}/{n} done ({summary}; score skipped)")
        return case_status
    append(f"{n}/{n} running evader score ({summary})")
    score_code = run_evader(sim_dir, "score", "--root", ANALYSIS_ROOT)
    append(
        f"{n}/{n} failed score status_code={score_code}"
        if score_code
        else f"{n}/{n} done ({summary})"
    )
    return score_code or case_status
