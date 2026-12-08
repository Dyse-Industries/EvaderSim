"""Command-line entry point for driving the Gazebo SITL simulation stack."""

from __future__ import annotations

import datetime
import getpass
import os
import re
import shutil
import subprocess
import sys
from collections.abc import Sequence
from dataclasses import dataclass, field
from pathlib import Path

from evadersim_py.runtime import (
    analyze_last_run,
    run_test,
    save_last_run,
)

USAGE = """\
usage: evadersim <verb> [args] [, <verb> [args]...]

  Verbs are separated by commas (`,`) and run in order.
  The chain stops at the first verb that fails and exits with its code.
  log, rqt and attach do not return, so they can only be the last verb.
  Example: evadersim build, sim --world assets/worlds/offroad_drive.sdf, rqt

  build [all | service...]
      build compose images. No args or all builds every image (sim, test and
      analysis profiles); name services to build only those.
  sim [start flags] [compose up args...]
      start the browser session in the background; open http://localhost:8090/
      The companion flies the quad. Take the sticks: the bridge moves Guided to Loiter
      and the goal server stops sending. Use evadersim log to follow container output.
  log [compose logs args...]
      follow compose logs for the running session (default: -f).
  validate <smoke|track|all> [start flags]
      run one procedure on a fresh stack, then evader analyze on its bag
  sweep [--shapes ...] [--sizes ...] [--speeds ...] [--seeds N]
        [--rover-model NAME] [--no-score] [--dry-run]
      run the closed-path track grid (rectangle, triangle, asterisk); evader analyze
      per case, then evader score once. Progress log: tail -f sim/results/sweep.status.
      --rover-model selects Gazebo model:// name (default evadersim_rover).
  sweep --overnight [--seeds N] [--dry-run]
      the full grid on evadersim_rover, plus the matched medium/nominal rectangle
      case on evadersim_rover_heavy. Failed cases are recorded and the run
      continues; evader score runs once at the end.
      start flags (sim and validate): --rover-north N --rover-east E --rover-heading DEG
      --world FILE --rc FILE [--battery-low-fraction F]
      FILE is under this directory. The world name is the file stem and must match
      the sdf world name. Default pose is 3 m north, heading 0. Default world is
      assets/worlds/air_ground.sdf (use --world for offroad_drive.sdf).
      --rc is a stick trace for track. battery-low-fraction defaults to 1.0 for validate.
      Armed is not a flag.
  attach [name] [command...]
      shell in the running companion (ROS 2 sourced). A command runs there instead.
      name selects among companions when more than one is up.
  rqt
      open the rqt viewer on the Mac through XQuartz (companion image,
      ros2 launch evader_companion rqt.launch.py). The sim must be running.
      The perspective is mounted read-write: Perspectives, Export saves over the repo file.
  stop|down [--no-analysis] [--strict]
      stop the session and any validate run; then evader analyze on the last run.
      --no-analysis (or EVADER_SKIP_ANALYSIS=1) skips analysis.
      --strict (or EVADER_ANALYSIS_STRICT=1) propagates analysis exit code.

Analysis, scoring and pruning without the sim are evader-py's evader command
(evader --help); results are under sim/results/analysis.
"""

_WORLD_NAME_RE = re.compile(r'<world name="([^"]*)"')
_ROS_SOURCE = "source /opt/ros/jazzy/setup.bash && source /opt/evader/setup.bash"
# These never return on their own, so nothing can run after them.
_FINAL_VERBS = frozenset(("log", "rqt", "attach"))
# False while a chain has verbs left to run: _exec then waits instead of replacing the process.
_replace_process = True


@dataclass
class _StartConfig:
    rover_north: str = "3"
    rover_east: str = "0"
    rover_heading: str = "0"
    world_file: str = "/sim/assets/worlds/air_ground.sdf"
    world_name: str = "air_ground"
    rc_file: str = ""
    battery_low_fraction: str = ""
    positional: list[str] = field(default_factory=list)


def _err(message: str) -> None:
    sys.stderr.write(f"{message}\n")


def _out(message: str) -> None:
    sys.stdout.write(f"{message}\n")


def _resolve_sim_dir() -> Path:
    env_dir = os.environ.get("EVADERSIM_SIM_DIR")
    if env_dir:
        candidate = Path(env_dir)
        if (candidate / "compose.yaml").is_file():
            return candidate.resolve()

    pkg_dir = Path(__file__).resolve().parent
    for candidate in (pkg_dir.parents[2], Path("/workspace/sim"), Path("/sim")):
        if (candidate / "compose.yaml").is_file():
            return candidate.resolve()

    _err(
        "evadersim: could not locate sim/ directory containing compose.yaml (set EVADERSIM_SIM_DIR)"
    )
    raise SystemExit(1)


def _init_env() -> None:
    os.environ.setdefault("USERNAME", getpass.getuser())
    os.environ.setdefault("USER_UID", str(os.getuid()))
    os.environ.setdefault("USER_GID", str(os.getgid()))
    os.environ.setdefault("STAMP", datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S"))


def _require_docker(cmd: str) -> None:
    if not Path("/.dockerenv").exists():
        return
    docker = shutil.which("docker")
    if docker is None:
        _err(
            f"evadersim: '{cmd}' cannot run inside a container without Docker access; run it on the host."
        )
        raise SystemExit(1)
    probe = subprocess.run(
        [docker, "info"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False
    )
    if probe.returncode != 0:
        _err(
            f"evadersim: '{cmd}' cannot run inside a container without Docker access; run it on the host."
        )
        raise SystemExit(1)


def _exec(argv: Sequence[str]) -> None:
    if _replace_process:
        os.execvp(argv[0], list(argv))
    raise SystemExit(subprocess.run(list(argv), check=False).returncode)


def _resolve_sim_relpath(sim_dir: Path, raw: str, label: str) -> tuple[str, Path]:
    if raw.startswith("/sim/"):
        rel = raw[len("/sim/") :]
        return raw, sim_dir / rel
    if raw.startswith("/"):
        _err(f"{label} must be under sim/: {raw}")
        raise SystemExit(2)
    return f"/sim/{raw}", sim_dir / raw


def _set_world(sim_dir: Path, cfg: _StartConfig, raw: str) -> None:
    world_file, host_path = _resolve_sim_relpath(sim_dir, raw, "world file")
    if not host_path.is_file():
        _err(f"world file not found: {host_path}")
        raise SystemExit(2)
    stem = host_path.stem
    match = _WORLD_NAME_RE.search(host_path.read_text(encoding="utf-8", errors="replace"))
    name = match.group(1) if match else ""
    if name != stem:
        _err(f'world name "{name}" does not match the file stem "{stem}"')
        raise SystemExit(2)
    cfg.world_file = world_file
    cfg.world_name = stem


def _set_rc(sim_dir: Path, cfg: _StartConfig, raw: str) -> None:
    rc_file, host_path = _resolve_sim_relpath(sim_dir, raw, "RC file")
    if not host_path.is_file():
        _err(f"RC file not found: {host_path}")
        raise SystemExit(2)
    cfg.rc_file = rc_file


def _parse_start(sim_dir: Path, args: Sequence[str], cfg: _StartConfig) -> _StartConfig:
    idx = 0
    while idx < len(args):
        flag = args[idx]
        if flag in (
            "--rover-north",
            "--rover-east",
            "--rover-heading",
            "--world",
            "--rc",
            "--battery-low-fraction",
        ):
            if idx + 1 >= len(args):
                _err(f"missing value for {flag}")
                raise SystemExit(2)
            val = args[idx + 1]
            if flag == "--rover-north":
                cfg.rover_north = val
            elif flag == "--rover-east":
                cfg.rover_east = val
            elif flag == "--rover-heading":
                cfg.rover_heading = val
            elif flag == "--world":
                _set_world(sim_dir, cfg, val)
            elif flag == "--rc":
                _set_rc(sim_dir, cfg, val)
            else:
                cfg.battery_low_fraction = val
            idx += 2
        else:
            cfg.positional.append(flag)
            idx += 1
    return cfg


def _export_start(cfg: _StartConfig) -> None:
    os.environ["ROVER_NORTH"] = cfg.rover_north
    os.environ["ROVER_EAST"] = cfg.rover_east
    os.environ["ROVER_HEADING"] = cfg.rover_heading
    os.environ["WORLD_FILE"] = cfg.world_file
    os.environ["WORLD_NAME"] = cfg.world_name
    os.environ["RC_FILE"] = cfg.rc_file
    os.environ["BATTERY_LOW_FRACTION"] = cfg.battery_low_fraction or "1.0"


def _docker_ps_ids(*filters: str) -> list[str]:
    argv = ["docker", "ps", "-q"]
    for flt in filters:
        argv.extend(["--filter", flt])
    proc = subprocess.run(argv, capture_output=True, text=True, check=True)
    return [line.strip() for line in proc.stdout.splitlines() if line.strip()]


def _docker_name(cid: str) -> str:
    proc = subprocess.run(
        ["docker", "ps", "--filter", f"id={cid}", "--format", "{{.Names}}"],
        capture_output=True,
        text=True,
        check=True,
    )
    return proc.stdout.strip()


def _cmd_rqt(sim_dir: Path, args: Sequence[str]) -> None:
    if args:
        _err(f"unknown argument: {args[0]}")
        _err(USAGE)
        raise SystemExit(2)

    ids = _docker_ps_ids(
        "label=com.docker.compose.service=gz", "label=com.docker.compose.project=sim"
    )
    if not ids:
        _err("no sim is running. Start one with: evadersim sim")
        raise SystemExit(1)
    if len(ids) > 1:
        _err("more than one Gazebo container is running:")
        for cid in ids:
            _err(f"  {_docker_name(cid)}")
        raise SystemExit(1)

    if (
        subprocess.run(
            ["docker", "image", "inspect", "evader-companion:dev"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        ).returncode
        != 0
    ):
        _err("image evader-companion:dev is missing. Build it with: evadersim build companion")
        raise SystemExit(1)
    if shutil.which("xhost") is None:
        _err("xhost is not on PATH. Open XQuartz, then run this again.")
        raise SystemExit(1)
    if subprocess.run(["xhost", "+localhost"], check=False).returncode != 0:
        _err(
            "XQuartz refused the display. In XQuartz: Settings, Security, Allow connections from network clients. "
            "Quit XQuartz, reopen it, then run this again."
        )
        raise SystemExit(1)

    perspective = (
        sim_dir.parent
        / "ros"
        / "src"
        / "evader_companion"
        / "perspectives"
        / "evadersim.perspective"
    )
    # Read-write so Perspectives, Export saves the layout back to the repo file.
    mount = (
        f"{perspective}:/opt/evader/share/evader_companion/perspectives/evadersim.perspective:rw"
    )
    _exec(
        [
            "docker",
            "run",
            "--rm",
            "--network",
            f"container:{ids[0]}",
            "-e",
            "ROS_DOMAIN_ID=11",
            "-e",
            "FASTDDS_BUILTIN_TRANSPORTS=UDPv4",
            "-e",
            "DISPLAY=host.docker.internal:0",
            "-v",
            mount,
            "evader-companion:dev",
            "ros2",
            "launch",
            "evader_companion",
            "rqt.launch.py",
        ]
    )


def _cmd_attach(args: Sequence[str]) -> None:
    ids = _docker_ps_ids(
        "label=com.docker.compose.service=companion",
        "label=com.docker.compose.project=sim",
        "label=com.docker.compose.oneoff=False",
    )
    entries = [(cid, _docker_name(cid)) for cid in ids]
    rest = list(args)
    if rest:
        want = rest[0]
        matched = [(cid, name) for cid, name in entries if want in (cid, cid[:12], name)]
        if matched:
            entries = matched
            rest.pop(0)
    if not entries:
        _err("no companion is running. Start one with: evadersim sim")
        _err("a validate run (evadersim validate track) has one until the case exits.")
        raise SystemExit(1)
    if len(entries) > 1:
        _err("more than one companion is running:")
        for _, name in entries:
            _err(f"  {name}")
        _err("pick one: evadersim attach <name>")
        raise SystemExit(1)

    cid = entries[0][0]
    is_tty = sys.stdin.isatty()
    if not rest:
        if not is_tty:
            _err("companion shell needs a terminal")
            raise SystemExit(1)
        _exec(["docker", "exec", "-it", cid, "bash", "-c", f"{_ROS_SOURCE} && exec bash -i"])
    flags = "-it" if is_tty else "-i"
    _exec(
        ["docker", "exec", flags, cid, "bash", "-c", f'{_ROS_SOURCE} && exec "$@"', "bash", *rest]
    )


def _cmd_validate(sim_dir: Path, args: Sequence[str]) -> None:
    if not args:
        _err("missing procedure")
        _err(USAGE)
        raise SystemExit(2)
    procedure, *rest = args
    cfg = _parse_start(sim_dir, rest, _StartConfig())
    if cfg.positional:
        _err(f"unknown argument: {cfg.positional[0]}")
        _err(USAGE)
        raise SystemExit(2)
    _export_start(cfg)
    if procedure == "all":
        smoke_status = run_test(sim_dir, "smoke")
        if smoke_status != 0:
            raise SystemExit(smoke_status)
        raise SystemExit(run_test(sim_dir, "track"))
    if procedure not in ("smoke", "track"):
        _err(f"unknown procedure {procedure}")
        _err(USAGE)
        raise SystemExit(2)
    raise SystemExit(run_test(sim_dir, procedure))


def _cmd_stop(sim_dir: Path, args: Sequence[str]) -> None:
    for arg in args:
        if arg == "--no-analysis":
            os.environ["EVADER_SKIP_ANALYSIS"] = "1"
        elif arg == "--strict":
            os.environ["EVADER_ANALYSIS_STRICT"] = "1"
        else:
            _err(f"unknown argument: {arg}")
            _err(USAGE)
            raise SystemExit(2)
    subprocess.run(
        [
            "docker",
            "compose",
            "-p",
            "sim",
            "--profile",
            "sim",
            "--profile",
            "test",
            "--profile",
            "analysis",
            "down",
            "--remove-orphans",
        ],
        cwd=sim_dir,
        check=True,
    )
    subprocess.run(
        ["docker", "compose", "-p", "sim-training", "down", "--remove-orphans"],
        cwd=sim_dir,
        check=True,
    )
    subprocess.run(
        ["docker", "compose", "-p", "sim-tests", "down", "--remove-orphans"],
        cwd=sim_dir,
        check=True,
    )
    raise SystemExit(analyze_last_run(sim_dir))


def _dispatch(sim_dir: Path, cmd: str, args: Sequence[str]) -> None:
    _require_docker(cmd)

    if cmd == "sweep":
        prev = os.environ.get("PYTHONPATH", "")
        sim_py = str(sim_dir / "evadersim-py")
        os.environ["PYTHONPATH"] = f"{sim_py}:{prev}" if prev else sim_py
        if "--overnight" not in args:
            _exec([sys.executable, "-m", "evadersim_py.sweep", *args])
        rest = [a for a in args if a != "--overnight"]
        # Failed nominal cases do not stop the heavy phase. evader score runs once,
        # after the heavy phase, over both rovers' analyzed runs.
        nominal = subprocess.run(
            [sys.executable, "-m", "evadersim_py.sweep", "--no-score", *rest]
        ).returncode
        heavy = subprocess.run(
            [
                sys.executable,
                "-m",
                "evadersim_py.sweep",
                "--shapes",
                "rectangle",
                "--sizes",
                "medium",
                "--speeds",
                "nominal",
                "--rover-model",
                "evadersim_rover_heavy",
                *rest,
            ]
        ).returncode
        raise SystemExit(nominal or heavy)
    if cmd == "build":
        services = [] if list(args) == ["all"] else list(args)
        _exec(
            [
                "docker",
                "compose",
                "-p",
                "sim",
                "--profile",
                "sim",
                "--profile",
                "test",
                "--profile",
                "analysis",
                "build",
                *services,
            ]
        )
    if cmd == "sim":
        cfg = _parse_start(sim_dir, args, _StartConfig())
        _export_start(cfg)
        os.environ.setdefault("TEST", "sim")
        os.environ.setdefault("CASE", "session")
        (sim_dir / "results" / os.environ["TEST"] / os.environ["CASE"] / "companion").mkdir(
            parents=True, exist_ok=True
        )
        save_last_run(sim_dir)
        _exec(["docker", "compose", "-p", "sim", "--profile", "sim", "up", "-d", *cfg.positional])
    if cmd == "log":
        _exec(["docker", "compose", "-p", "sim", "logs", *(args or ["-f"])])
    if cmd == "validate":
        _cmd_validate(sim_dir, args)
    if cmd == "attach":
        _cmd_attach(args)
    if cmd == "rqt":
        _cmd_rqt(sim_dir, args)
    if cmd in ("stop", "down"):
        _cmd_stop(sim_dir, args)

    _err(f"unknown command {cmd}")
    _err(USAGE)
    raise SystemExit(2)


def _split_chain(args: Sequence[str]) -> list[tuple[str, list[str]]]:
    """Split ``build, sim --world W, rqt`` into ``[(build, []), (sim, [--world, W]), (rqt, [])]``."""
    segments: list[list[str]] = [[]]
    for arg in args:
        if arg == "," or arg.endswith(","):
            if arg != ",":
                segments[-1].append(arg[:-1])
            segments.append([])
        else:
            segments[-1].append(arg)
    if any(not seg for seg in segments):
        _err("evadersim: empty verb segment around ','")
        raise SystemExit(2)
    for seg in segments[:-1]:
        if seg[0] in _FINAL_VERBS:
            _err(f"{seg[0]} does not return, so it must be the last verb")
            raise SystemExit(2)
    return [(seg[0], seg[1:]) for seg in segments]


def _exit_code(exc: SystemExit) -> int:
    if exc.code is None:
        return 0
    return exc.code if isinstance(exc.code, int) else 1


def main(argv: Sequence[str] | None = None) -> None:
    """Run the ``evadersim`` CLI."""
    global _replace_process
    args = list(sys.argv[1:] if argv is None else argv)
    if not args:
        _err(USAGE)
        raise SystemExit(2)
    if args[0] in ("-h", "--help", "help"):
        sys.stdout.write(USAGE)
        raise SystemExit(0)
    chain = _split_chain(args)

    sim_dir = _resolve_sim_dir()
    os.chdir(sim_dir)
    stamp_given = "STAMP" in os.environ
    _init_env()
    base_env = dict(os.environ)
    for idx, (verb, verb_args) in enumerate(chain):
        # Each verb sees the environment it would get run on its own, with its own STAMP.
        os.environ.clear()
        os.environ.update(base_env)
        if not stamp_given:
            os.environ["STAMP"] = datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        _replace_process = idx == len(chain) - 1
        if len(chain) > 1:
            _out(f"evadersim: {verb} {' '.join(verb_args)}".rstrip())
        try:
            _dispatch(sim_dir, verb, verb_args)
        except SystemExit as exc:
            code = _exit_code(exc)
            if code != 0 or _replace_process:
                raise SystemExit(code) from None


if __name__ == "__main__":
    main()
