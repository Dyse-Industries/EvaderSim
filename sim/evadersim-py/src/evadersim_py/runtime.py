"""Host-side test stack orchestration formerly in scripts/run_set.sh."""

from __future__ import annotations

import datetime
import json
import os
import subprocess
import sys
from pathlib import Path

# The analysis root as the analysis container sees it (sim/ is mounted at /sim).
ANALYSIS_ROOT = "/sim/results/analysis"


def save_last_run(sim_dir: Path) -> None:
    """Write ``results/.last_run`` from ``TEST`` / ``CASE`` / ``STAMP``."""
    test = os.environ.get("TEST", "sim")
    case = os.environ.get("CASE", "session")
    stamp = os.environ["STAMP"]
    (sim_dir / "results" / test / case).mkdir(parents=True, exist_ok=True)
    (sim_dir / "results" / ".last_run").write_text(
        f"TEST={test}\nCASE={case}\nSTAMP={stamp}\n",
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


def prepare_test_case(  # noqa: PLR0913
    sim_dir: Path,
    procedure: str,
    *,
    rover_north: str | None = None,
    rover_east: str | None = None,
    rover_heading: str | None = None,
    world_file: str | None = None,
    world_name: str | None = None,
    rc_file: str | None = None,
    battery_low_fraction: str | None = None,
    case: str | None = None,
) -> dict[str, str]:
    """Export compose env for one smoke/track procedure and return the resolved fields."""
    if procedure not in ("smoke", "track"):
        raise ValueError(f"unknown procedure {procedure!r}; expected smoke or track")

    north = rover_north if rover_north is not None else os.environ.get("ROVER_NORTH", "3")
    east = rover_east if rover_east is not None else os.environ.get("ROVER_EAST", "0")
    heading = rover_heading if rover_heading is not None else os.environ.get("ROVER_HEADING", "0")
    w_file = world_file or os.environ.get("WORLD_FILE", "/sim/assets/worlds/air_ground.sdf")
    w_name = world_name or os.environ.get("WORLD_NAME", "air_ground")
    rc = rc_file if rc_file is not None else os.environ.get("RC_FILE", "")
    batt = (
        battery_low_fraction
        if battery_low_fraction is not None
        else os.environ.get("BATTERY_LOW_FRACTION", "1.0")
    )
    if rc and procedure != "track":
        raise ValueError(f"{procedure} does not drive; an RC file is only for track")

    rc_tag = ""
    if rc:
        base = Path(rc).name
        rc_tag = f"__{Path(base).stem}"

    rover_model = os.environ.get("ROVER_MODEL", "evadersim_rover")
    rover_tag = "" if rover_model == "evadersim_rover" else f"__{rover_model}"

    resolved_case = (
        case
        or os.environ.get("CASE")
        or (f"{w_name}__n{north}_e{east}_h{heading}{rc_tag}{rover_tag}")
    )
    stamp = os.environ.get("STAMP") or datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")

    env = {
        "TEST": procedure,
        "CASE": resolved_case,
        "STAMP": stamp,
        "WORLD_FILE": w_file,
        "WORLD_NAME": w_name,
        "ROVER_NORTH": north,
        "ROVER_EAST": east,
        "ROVER_HEADING": heading,
        "ROVER_MODEL": rover_model,
        "RC_FILE": rc,
        "BATTERY_LOW_FRACTION": batt or "1.0",
        "MISSION": os.environ.get("MISSION", "none"),
        "FOLLOW_DURATION_S": os.environ.get("FOLLOW_DURATION_S", "3600.0"),
    }
    os.environ.update(env)
    (sim_dir / "results" / procedure / resolved_case / "companion").mkdir(
        parents=True, exist_ok=True
    )
    save_last_run(sim_dir)
    return env


def write_env_manifest(sim_dir: Path) -> None:
    """Record env/sw identity beside the run (best-effort)."""
    repo_root = sim_dir.parent
    case = os.environ["CASE"]
    test = os.environ["TEST"]
    world_file = os.environ.get("WORLD_FILE", "")
    out_path = sim_dir / "results" / test / case / "env_manifest.json"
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
        out_path.write_text(
            json.dumps(
                collect_env_sw(
                    repo_root,
                    world_file=world_file,
                    image_digests=digests,
                    rover_model=os.environ.get("ROVER_MODEL", "evadersim_rover"),
                ),
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )
    except Exception as exc:
        sys.stderr.write(f"env_manifest: skipped ({exc})\n")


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


def run_evader(sim_dir: Path, *args: str) -> int:
    """Run evader-py's ``evader`` command in the analysis container; returns its exit code.

    The container mounts ``sim/`` at ``/sim``, so paths under ``/sim/results`` reach it.
    """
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
    return subprocess.run(
        [*_COMPOSE_RUN, "analysis", *args],
        cwd=sim_dir,
        check=False,
    ).returncode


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
    test_name = test or os.environ.get("TEST", "")
    case_name = case or os.environ.get("CASE", "")
    run_path = sim_dir / "results" / test_name / case_name / "run.json"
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


def run_test(sim_dir: Path, procedure: str) -> int:
    """Build (unless skipped), run one compose test procedure, tear down, then ``evader analyze``.

    The test container exits 0 so compose does not treat procedure warnings as a
    stack failure. Soft outcomes come from ``run.json`` ``status_code`` and are
    printed here; that value is returned to the host CLI / sweep.
    """
    env = prepare_test_case(sim_dir, procedure)
    write_env_manifest(sim_dir)

    sys.stdout.write(
        f"=== {env['TEST']}  world {env['WORLD_NAME']}  "
        f"rover {env['ROVER_NORTH']} N {env['ROVER_EAST']} E heading {env['ROVER_HEADING']} "
        f"model {env['ROVER_MODEL']} ===\n"
    )
    if os.environ.get("SWEEP_SHAPE"):
        sys.stdout.write(
            f"    path: shape={os.environ['SWEEP_SHAPE']} "
            f"size_m={os.environ.get('SWEEP_SIZE_M')} "
            f"speed_mps={os.environ.get('SWEEP_SPEED_MPS')} "
            f"seed={os.environ.get('SWEEP_SEED', '0')} case={env['CASE']}\n"
        )
    sys.stdout.write(f"    logs: sim/results/{env['TEST']}/{env['CASE']}/\n")

    if os.environ.get("EVADER_SKIP_BUILD", "0") not in ("1", "true"):
        subprocess.run(
            [
                "docker",
                "compose",
                "-p",
                "sim",
                "--profile",
                "test",
                "build",
                "companion",
            ],
            cwd=sim_dir,
            check=True,
        )
        subprocess.run(
            [
                "docker",
                "compose",
                "-p",
                "sim",
                "--profile",
                "test",
                "build",
                "test",
            ],
            cwd=sim_dir,
            check=True,
        )

    up = subprocess.run(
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
        check=False,
    )
    subprocess.run(
        ["docker", "compose", "-p", "sim", "--profile", "test", "down"],
        cwd=sim_dir,
        check=False,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    status = procedure_status(sim_dir, env["TEST"], env["CASE"])
    if up.returncode != 0:
        # Infrastructure / unexpected container failure (runner always exits 0).
        sys.stderr.write(f"test: compose exited {up.returncode}\n")
        if status == 0:
            status = up.returncode
    if status != 0:
        run_path = sim_dir / "results" / env["TEST"] / env["CASE"] / "run.json"
        sys.stderr.write(
            f"test: procedure warning status_code={status} "
            f"(see {run_path.relative_to(sim_dir) if run_path.is_file() else run_path})\n"
        )
    analysis_status = analyze_last_run(sim_dir)
    return analysis_status or status
