"""Host-side SITL scenario runner and compose orchestration."""

from __future__ import annotations

import argparse
import datetime
import json
import os
import random
import subprocess
import sys
from dataclasses import asdict, dataclass, field
from itertools import product
from pathlib import Path
from typing import Any

# The analysis root as the analysis container sees it (sim/ is mounted at /sim).
ANALYSIS_ROOT = "/sim/results/analysis"

LIGHTING_PRESETS = ("cave", "normal", "ultra-bright")
SWEEP_ROVER_MODELS = ("evadersim_rover", "evadersim_rover_heavy")
SWEEP_WORLDS = ("air_ground", "offroad_drive")
SWEEP_SHAPES = ("rectangle", "triangle", "asterisk")
SWEEP_SIZES = {"small": 4.0, "medium": 8.0, "large": 12.0}
SWEEP_SPEEDS = {"slow": 0.8, "nominal": 1.5, "fast": 2.4}

_COMPOSE_RUN = (
    "docker",
    "compose",
    "-p",
    "sim",
    "--profile",
    "analysis",
    "run",
    "--rm",
    "--no-deps",
)


@dataclass(frozen=True)
class Step:
    """One procedure step inside a SITL scenario."""

    kind: str
    params: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class Scenario:
    """Complete specification for a single SITL simulation run."""

    name: str  # results bucket: sim, smoke, launch, track
    case: str
    world_file: str
    world_name: str
    pose: dict[str, float]
    rover_model: str
    steps: tuple[Step, ...]
    record: bool
    battery_low_fraction: str
    quad_alt_m: str
    lighting: str

    def to_dict(self) -> dict[str, Any]:
        """Serialize to a JSON-friendly dictionary."""
        return asdict(self)


def save_last_run(sim_dir: Path) -> None:
    """Write ``results/.last_run`` from ``TEST`` / ``CASE`` / ``STAMP``."""
    test = os.environ.get("TEST", "sim")
    case = os.environ.get("CASE", "session")
    stamp = os.environ["STAMP"]
    (sim_dir / "results" / test / case).mkdir(parents=True, exist_ok=True)
    (sim_dir / "results" / ".last_run").write_text(
        f"TEST={test}\nCASE={case}\nSTAMP={stamp}\n", encoding="utf-8"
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
    if scenario.name not in ("sim", "smoke", "launch", "track"):
        raise ValueError(f"unknown scenario {scenario.name!r}")

    north = f"{float(scenario.pose.get('n', 3.0)):g}"
    east = f"{float(scenario.pose.get('e', 0.0)):g}"
    heading = f"{float(scenario.pose.get('yaw_deg', 0.0)):g}"

    rc = ""
    path_params: dict[str, Any] = {}
    for step in scenario.steps:
        if step.kind == "drive_rc":
            rc = str(step.params.get("rc_file", ""))
        elif step.kind == "drive_path":
            path_params = dict(step.params)

    if rc and scenario.name not in ("sim", "track"):
        raise ValueError(f"{scenario.name} does not drive; an RC file is only for track")

    rc_tag = f"__{Path(Path(rc).name).stem}" if rc else ""
    rover_tag = "" if scenario.rover_model == "evadersim_rover" else f"__{scenario.rover_model}"
    resolved_case = scenario.case or (
        f"{scenario.world_name}__n{north}_e{east}_h{heading}{rc_tag}{rover_tag}"
    )
    stamp = os.environ.get("STAMP") or datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")

    env = {
        "TEST": scenario.name,
        "CASE": resolved_case,
        "STAMP": stamp,
        "WORLD_FILE": scenario.world_file,
        "WORLD_NAME": scenario.world_name,
        "ROVER_NORTH": north,
        "ROVER_EAST": east,
        "ROVER_HEADING": heading,
        "ROVER_MODEL": scenario.rover_model,
        "RC_FILE": rc,
        "RECORD": "true" if scenario.record else "false",
        "BATTERY_LOW_FRACTION": scenario.battery_low_fraction or "1.0",
        "FOLLOW_DURATION_S": os.environ.get("FOLLOW_DURATION_S", "3600.0"),
    }
    os.environ.update(env)

    for env_key, value in (
        ("QUAD_ALT_M", scenario.quad_alt_m),
        ("WORLD_LIGHTING", scenario.lighting),
    ):
        if value:
            os.environ[env_key] = value
            env[env_key] = value
        else:
            os.environ.pop(env_key, None)

    if path_params:
        sweep_env = {
            "SWEEP_SHAPE": str(path_params["shape"]),
            "SWEEP_SIZE_M": str(path_params["size_m"]),
            "SWEEP_SPEED_MPS": str(path_params["speed_mps"]),
            "SWEEP_SEED": str(path_params.get("seed", 0)),
        }
        os.environ.update(sweep_env)
        env.update(sweep_env)
    else:
        for key in ("SWEEP_SHAPE", "SWEEP_SIZE_M", "SWEEP_SPEED_MPS", "SWEEP_SEED"):
            os.environ.pop(key, None)

    run_dir = sim_dir / "results" / scenario.name / resolved_case
    (run_dir / "companion").mkdir(parents=True, exist_ok=True)
    resolved = Scenario(
        name=scenario.name,
        case=resolved_case,
        world_file=scenario.world_file,
        world_name=scenario.world_name,
        pose=dict(scenario.pose),
        rover_model=scenario.rover_model,
        steps=scenario.steps,
        record=scenario.record,
        battery_low_fraction=env["BATTERY_LOW_FRACTION"],
        quad_alt_m=scenario.quad_alt_m,
        lighting=scenario.lighting,
    )
    (run_dir / "scenario.json").write_text(
        json.dumps(resolved.to_dict(), indent=2) + "\n", encoding="utf-8"
    )
    save_last_run(sim_dir)
    return env


def write_env_manifest(sim_dir: Path) -> None:
    """Record env/sw identity beside the run (best-effort)."""
    repo_root = sim_dir.parent
    out_path = sim_dir / "results" / os.environ["TEST"] / os.environ["CASE"] / "env_manifest.json"
    try:
        sys.path.insert(0, str(repo_root / "evader-py" / "src"))
        from evader_py.host.manifest import collect_env_sw

        digests: dict[str, str] = {}
        # Image names of the companion, test and analysis services in compose.yaml.
        for img in ("evader-companion:dev", "evader:harness", "evader:analysis"):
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
            world_file=os.environ.get("WORLD_FILE", ""),
            image_digests=digests,
            rover_model=os.environ.get("ROVER_MODEL", "evadersim_rover"),
        )
        out_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    except Exception as exc:
        sys.stderr.write(f"env_manifest: skipped ({exc})\n")


def run_evader(sim_dir: Path, *args: str) -> int:
    """Run evader-py's ``evader`` command in the analysis container; returns its exit code."""
    if (
        subprocess.run(
            ["docker", "image", "inspect", "evader:analysis"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        ).returncode
        != 0
    ):
        subprocess.run(
            ["docker", "compose", "-p", "sim", "--profile", "analysis", "build", "analysis"],
            cwd=sim_dir,
            check=False,
            stdout=subprocess.DEVNULL,
        )
    return subprocess.run([*_COMPOSE_RUN, "analysis", *args], cwd=sim_dir, check=False).returncode


def analyze_last_run(sim_dir: Path) -> int:
    """``evader analyze`` on ``results/.last_run``; non-zero only with EVADER_ANALYSIS_STRICT=1."""
    if os.environ.get("EVADER_SKIP_ANALYSIS", "0") in ("1", "true"):
        sys.stdout.write("analysis: skipped (EVADER_SKIP_ANALYSIS)\n")
        return 0
    if not load_last_run(sim_dir):
        sys.stderr.write("analysis: no results/.last_run; skipped\n")
        return 0
    run = f"/sim/results/{os.environ['TEST']}/{os.environ['CASE']}"
    status = run_evader(
        sim_dir,
        "analyze",
        "--root",
        ANALYSIS_ROOT,
        "--run",
        run,
        "--stamp",
        os.environ["STAMP"],
        "--params",
        "/opt/sim.yaml",
    )
    if status != 0:
        sys.stderr.write(f"analysis: evader analyze exited {status}\n")
        if os.environ.get("EVADER_ANALYSIS_STRICT", "0") == "1":
            return status
    return 0


def procedure_status(sim_dir: Path, test: str | None = None, case: str | None = None) -> int:
    """Logical status from ``run.json`` (``status_code``), or 3 when missing."""
    run_path = (
        sim_dir
        / "results"
        / (test or os.environ.get("TEST", ""))
        / (case or os.environ.get("CASE", ""))
        / "run.json"
    )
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
    return 0 if data.get("step") == "done" else 3


def run_test(sim_dir: Path, scenario: Scenario) -> int:
    """Build (unless skipped), run one compose test scenario, tear down, then ``evader analyze``."""
    env = prepare_scenario(sim_dir, scenario)
    write_env_manifest(sim_dir)

    sys.stdout.write(
        json.dumps(
            {
                "test": env["TEST"],
                "world": env["WORLD_NAME"],
                "rover": {
                    "north": env["ROVER_NORTH"],
                    "east": env["ROVER_EAST"],
                    "heading": env["ROVER_HEADING"],
                    "model": env["ROVER_MODEL"],
                },
            },
            indent=2,
        )
        + "\n"
    )
    if env.get("SWEEP_SHAPE"):
        sys.stdout.write(
            f"    path: shape={env['SWEEP_SHAPE']} size_m={env['SWEEP_SIZE_M']} "
            f"speed_mps={env['SWEEP_SPEED_MPS']} seed={env['SWEEP_SEED']} case={env['CASE']}\n"
        )
    sys.stdout.write(f"    logs: sim/results/{env['TEST']}/{env['CASE']}/\n")

    if os.environ.get("EVADER_SKIP_BUILD", "0") not in ("1", "true"):
        for svc in ("companion", "test"):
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
    status = procedure_status(sim_dir, env["TEST"], env["CASE"])
    if up.returncode != 0:
        sys.stderr.write(f"test: compose exited {up.returncode}\n")
        status = status or up.returncode
    if status != 0:
        run_path = sim_dir / "results" / env["TEST"] / env["CASE"] / "run.json"
        rel = run_path.relative_to(sim_dir) if run_path.is_file() else run_path
        sys.stderr.write(f"test: procedure warning status_code={status} (see {rel})\n")
    return analyze_last_run(sim_dir) or status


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
    alts = [str(ns.alt)] if ns.alt is not None else ([str(a) for a in ns.alts] if ns.alts else [""])
    lights = (
        [ns.lighting] if ns.lighting is not None else (list(ns.lightings) if ns.lightings else [""])
    )

    scenarios: list[Scenario] = []
    for rm, w, sh, sz, sp, sd, alt, lt in product(
        rovers, worlds, ns.shapes, ns.sizes, ns.speeds, range(ns.seeds), alts, lights
    ):
        case = f"sweep_{rm.removeprefix('evadersim_')}_{w}_{sh}_{sz}_{sp}_s{sd}"
        if alt:
            case += f"_alt{alt.replace('.', 'p')}"
        if lt:
            case += f"_{lt.replace('-', '_')}"
        step_params = {
            "shape": sh,
            "size_m": SWEEP_SIZES[sz],
            "size_label": sz,
            "speed_mps": SWEEP_SPEEDS[sp],
            "speed_label": sp,
            "seed": sd,
        }
        scenarios.append(
            Scenario(
                name="track",
                case=case,
                world_file=f"/sim/assets/worlds/{w}.sdf",
                world_name=w,
                pose={"n": 3.0, "e": 0.0, "yaw_deg": 0.0},
                rover_model=rm,
                steps=(Step("follow"), Step("drive_path", step_params)),
                record=True,
                battery_low_fraction="1.0",
                quad_alt_m=alt,
                lighting=lt,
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

    log = logging.getLogger(__name__)
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    rovers = list(dict.fromkeys(s.rover_model for s in scenarios))
    worlds = list(dict.fromkeys(s.world_name for s in scenarios))
    n = len(scenarios)
    status_path = sim_dir / "results" / "sweep.status"
    status_path.parent.mkdir(parents=True, exist_ok=True)
    status_path.write_text(
        f"0/{n} start rover_models={','.join(rovers)} worlds={','.join(worlds)}\n", encoding="utf-8"
    )

    def append(line: str) -> None:
        with status_path.open("a", encoding="utf-8") as fh:
            fh.write(line + "\n")

    os.environ["PYTHONPATH"] = (
        f"{sim_dir / 'evadersim-py' / 'src'}:{sim_dir.parent / 'ros' / 'src' / 'evader_operator'}:"
        f"{os.environ.get('PYTHONPATH', '')}"
    ).rstrip(":")
    failed: list[tuple[str, int]] = []
    for i, sc in enumerate(scenarios, start=1):
        p = sc.steps[1].params
        label = f"{sc.rover_model.removeprefix('evadersim_')}/{sc.world_name}/{p['shape']}/{p['size_label']}/{p['speed_label']} s{p['seed']}"
        os.environ.pop("STAMP", None)
        append(f"{i}/{n} running {label} ({n - i} left)")
        log.info("sweep [%d/%d] %s  (%d left)", i, n, label, n - i)
        if dry_run:
            append(f"{i}/{n} dry-run {label}")
            continue
        code = run_test(sim_dir, sc)
        if code != 0:
            failed.append((sc.case, code))
            append(f"{i}/{n} failed {label} status_code={code}")
        else:
            append(f"{i}/{n} ok {label}")

    case_status = 1 if failed else 0
    summary = f"{len(failed)} failed" if failed else "all passed"
    if dry_run:
        append(f"{n}/{n} done")
        return 0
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
