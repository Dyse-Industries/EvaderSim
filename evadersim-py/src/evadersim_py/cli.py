"""Command-line entry point for driving the Gazebo SITL simulation stack."""

from __future__ import annotations

import argparse
import datetime
import getpass
import os
import re
import shutil
import subprocess
import sys
import webbrowser
from collections.abc import Sequence
from importlib.resources import files
from pathlib import Path

from evader_py.goals import SWEEP_SHAPES, SWEEP_SIZES, SWEEP_SPEEDS, GoalBuilder
from evader_py.scenario import (
    LIGHTING_PRESETS,
    SWEEP_ROVER_MODELS,
    SWEEP_WORLDS,
    Scenario,
)
from evadersim_py.gz.adversaries import default_adversaries
from evadersim_py.paths import (
    CONTAINER_ASSETS,
    DEBUG,
    RESULTS_DIR_ENV,
    RUN_ID,
    SimPaths,
    assets_dir,
    run_directory,
    sim_paths,
)
from evadersim_py.scenario_orchestrator import (
    build_sweep_scenarios,
    build_test_images,
    format_verdict,
    prepare_scenario,
    run_sweep,
    run_test,
)

_WORLD_NAME_RE = re.compile(r'<world name="([^"]*)"')
_VALIDATE_PROCEDURES = ("smoke", "launch", "latch", "track", "evade")
_VALIDATE_CHOICES = (*_VALIDATE_PROCEDURES, "all")
_FOXGLOVE = Path("/Applications/Foxglove.app/Contents/MacOS/Foxglove")
_FOXGLOVE_URL = "foxglove://open?ds=foxglove-websocket&ds.url=ws://localhost:8765"
_ROS_SOURCE = "source /opt/evader/setup.bash"


def _err(msg: str) -> None:
    sys.stderr.write(f"{msg}\n")


def _compose_lines(compose_dir: Path, *args: str) -> tuple[str, ...]:
    compose = compose_dir / "compose.yaml"
    try:
        res = subprocess.run(
            ["docker", "compose", "-f", str(compose), "-p", "sim", *args],
            capture_output=True,
            text=True,
            check=False,
        )
    except OSError:
        return ()
    if res.returncode != 0:
        return ()
    return tuple(line.strip() for line in res.stdout.splitlines() if line.strip())


def _compose_profile_args(compose_dir: Path) -> tuple[str, ...]:
    profiles = _compose_lines(compose_dir, "config", "--profiles")
    return tuple(arg for p in profiles for arg in ("--profile", p))


def _compose_services(compose_dir: Path) -> tuple[str, ...]:
    return _compose_lines(compose_dir, *_compose_profile_args(compose_dir), "config", "--services")


def _require_docker(cmd: str) -> None:
    if not Path("/.dockerenv").exists():
        return
    docker = shutil.which("docker")
    ok = (
        docker is not None
        and subprocess.run(
            [docker, "info"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False
        ).returncode
        == 0
    )
    if not ok:
        _err(
            f"evadersim: '{cmd}' cannot run inside a container without Docker access; run it on the host."
        )
        raise SystemExit(1)


_foxglove_proc: subprocess.Popen[bytes] | None = None


def _foxglove_running() -> bool:
    return (
        subprocess.run(
            ["pgrep", "-x", "Foxglove"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        ).returncode
        == 0
    )


def _open_foxglove() -> None:
    """Open Foxglove on the live bridge and track its process handle."""
    global _foxglove_proc
    if not _FOXGLOVE.exists():
        return
    if _foxglove_proc is not None and _foxglove_proc.poll() is None:
        return
    if _foxglove_running():
        return
    _foxglove_proc = subprocess.Popen(
        [_FOXGLOVE, _FOXGLOVE_URL],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )


def _close_foxglove() -> None:
    """Close the tracked Foxglove process, or fall back to pkill for detached runs."""
    global _foxglove_proc
    proc = _foxglove_proc
    _foxglove_proc = None
    if proc is not None and proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            proc.kill()
        return
    if _FOXGLOVE.exists():
        subprocess.run(["pkill", "-f", "MacOS/Foxglove foxglove://"], check=False)


def _exec(argv: Sequence[str]) -> None:
    os.execvp(argv[0], list(argv))


def _resolve_world(raw: str) -> tuple[str, str]:
    host_path = assets_dir() / raw.removeprefix("assets/")

    if not host_path.is_file():
        _err(f"world file not found: {host_path}")
        raise SystemExit(2)
    match = _WORLD_NAME_RE.search(host_path.read_text(encoding="utf-8", errors="replace"))
    name = match.group(1) if match else ""
    if name != host_path.stem:
        _err(f'world name "{name}" does not match the file stem "{host_path.stem}"')
        raise SystemExit(2)
    return f"{CONTAINER_ASSETS}/worlds/{host_path.stem}.sdf", host_path.stem


def _docker_ps(*filters: str) -> list[tuple[str, str]]:
    argv = ["docker", "ps", "--format", "{{.ID}}\t{{.Names}}"]
    for flt in filters:
        argv.extend(["--filter", flt])
    out = subprocess.run(argv, capture_output=True, text=True, check=True).stdout
    return [tuple(line.split("\t", 1)) for line in out.splitlines() if "\t" in line]  # type: ignore[misc]


def _scenario_from_args(ns: argparse.Namespace, name: str) -> Scenario:
    world_arg = "assets/worlds/offroad_drive.sdf" if ns.off_road and ns.world is None else ns.world
    _world_file, world_name = _resolve_world(world_arg or "assets/worlds/air_ground.sdf")
    pose = {
        "n": float(ns.rover_north),
        "e": float(ns.rover_east),
        "yaw_deg": float(ns.rover_heading),
    }
    goals = GoalBuilder.build(name, pose=pose)
    raw_adv = getattr(ns, "adversaries", None)
    adv_count = 2 if (name == "evade" and raw_adv is None) else max(0, int(raw_adv or 0))

    return Scenario(
        name=name,
        world=world_name,
        pose=pose,
        rover="rover_heavy" if ns.heavy else (ns.rover_model or "rover"),
        lighting=ns.lighting or "",
        goals=goals,
        adversaries=default_adversaries(adv_count),
    )


def _cmd_build(paths: SimPaths, ns: argparse.Namespace) -> None:
    services = [] if list(ns.services) == ["all"] else list(ns.services)
    if services:
        services.insert(0, "--no-cache")
    profiles = _compose_profile_args(paths.compose_dir)
    _exec(["docker", "compose", "-p", "sim", *profiles, "build", *services])


def _cmd_sim(paths: SimPaths, ns: argparse.Namespace) -> None:
    os.environ[DEBUG] = "true" if ns.debug else "false"
    prepare_scenario(paths.results_dir, _scenario_from_args(ns, "sim"))
    compose = ["docker", "compose", "-p", "sim"]
    if ns.hitl:
        compose += ["-f", "compose.yaml", "-f", "compose.companion_hitl.yaml"]
        profile = "companion_hitl"
    else:
        profile = "operator"

    if ns.debug or ns.hitl:
        _open_foxglove()

    subprocess.run([*compose, "--profile", profile, "up", "-d", *ns.compose_args], check=True)
    if ns.detach:
        wait = [*compose, "--profile", profile, "up", "-d", "--wait"]
        raise SystemExit(subprocess.run(wait, check=False).returncode)
    ready = subprocess.run([*compose, "--profile", profile, "up", "-d", "--wait", "operator"])
    if ready.returncode == 0:
        webbrowser.open("http://localhost:8090/")
    _exec([*compose, "logs", "-f"])


def _cmd_log(_paths: SimPaths, ns: argparse.Namespace) -> None:
    _exec(["docker", "compose", "-p", "sim", "logs", "-f", *ns.services])


def _cmd_status(paths: SimPaths, ns: argparse.Namespace) -> None:
    from evadersim_py.status import print_status

    print_status(
        paths,
        tail=ns.tail,
        verbose=ns.verbose,
        show_all=ns.show_all,
    )


def _cmd_validate(paths: SimPaths, ns: argparse.Namespace) -> None:
    import json

    os.environ[DEBUG] = "true"
    names = _VALIDATE_PROCEDURES if ns.procedure == "all" else (ns.procedure,)
    verdicts: list[dict[str, object]] = []
    status_path = paths.results_dir / "validate.status"
    status_path.parent.mkdir(parents=True, exist_ok=True)

    def _record(verdict: dict[str, object]) -> None:
        verdicts.append(verdict)
        status_path.write_text(json.dumps(verdicts, indent=2) + "\n", encoding="utf-8")

    build_test_images(paths.compose_dir, no_cache=ns.no_cache)
    _open_foxglove()
    try:
        for name in names:
            status = run_test(
                paths,
                _scenario_from_args(ns, name),
                build_images=False,
                on_verdict=_record,
            )
            if status != 0:
                raise SystemExit(status)
    finally:
        _close_foxglove()
    raise SystemExit(0)


def _cmd_evaluate(paths: SimPaths, ns: argparse.Namespace) -> None:
    import json

    from evadersim_py.evaluate import evaluate_run

    run_id = ns.run
    if not run_id:
        last = paths.results_dir / ".last_run"
        kv = (
            dict(
                ln.split("=", 1)
                for ln in last.read_text(encoding="utf-8").splitlines()
                if "=" in ln
            )
            if last.is_file()
            else {}
        )
        run_id = kv.get(RUN_ID, "").strip()
    if not run_id:
        _err("evaluate: pass a run id or directory (or run a scenario first)")
        raise SystemExit(2)
    rdir = Path(run_id) if Path(run_id).is_dir() else run_directory(paths.results_dir, run_id)
    updated = evaluate_run(rdir)
    sc = Scenario.from_json(json.loads((rdir / "scenario.json").read_text(encoding="utf-8")))
    code = int(updated.get("status_code", 3))
    rel = (
        f"sim/{(rdir / 'run.json').resolve().relative_to(paths.results_dir.resolve())}"
        if rdir.resolve().is_relative_to(paths.results_dir.resolve())
        else str(rdir / "run.json")
    )
    sys.stdout.write(format_verdict(sc.name or rdir.name, code, updated, rel))
    if code != 0:
        raise SystemExit(code)


def _cmd_extract(paths: SimPaths, _ns: argparse.Namespace) -> None:
    from evader_py.replay.store import ReplayStore
    from evadersim_py.extract import scan_runs

    written = scan_runs(
        paths.results_dir / "runs", ReplayStore(paths.results_dir / "replays"), _ns.force
    )
    for path in written:
        sys.stdout.write(f"{path}\n")
    if not written:
        sys.stdout.write("extract: 0 run(s)\n")


def _cmd_sweep(paths: SimPaths, ns: argparse.Namespace) -> None:
    os.environ[DEBUG] = "true"
    scenarios = build_sweep_scenarios(ns)
    if ns.dry_run:
        raise SystemExit(run_sweep(paths, scenarios, dry_run=True))
    _open_foxglove()
    try:
        status = run_sweep(paths, scenarios)
    finally:
        _close_foxglove()
    raise SystemExit(status)


_PLAY_DOMAIN = "12"
# Host 8765 is the live sim's foxglove_bridge, so the replay's bridge goes on 8766.
_PLAY_PORT = "127.0.0.1:8766:8765"


def _require_companion_image() -> None:
    inspect = ["docker", "image", "inspect", "evader:ros"]
    if subprocess.run(inspect, capture_output=True, check=False).returncode != 0:
        _err("image evader:ros is missing. Build it with: evadersim build companion")
        raise SystemExit(1)


def _path_arg(raw: str) -> str:
    """Resolve an existing filesystem path against the caller's CWD before chdir."""
    return str(Path(raw).resolve()) if raw and Path(raw).exists() else raw


def _find_bag(results_dir: Path, raw: str) -> Path:
    """Bag folder for a path or the start of a run id. Blank is the newest finished run."""
    path = Path(raw)
    if raw and path.exists():
        path = path.parent if path.is_file() else path
        found = [*path.glob("metadata.yaml"), *path.glob("*/metadata.yaml")]
    else:
        runs = (results_dir / "runs").glob("*/*/metadata.yaml")
        found = [m for m in runs if m.parts[-3].startswith(raw)]
        if raw and len(found) > 1:
            _err(f"{len(found)} runs start with {raw}, newest first:")
            for m in sorted(found, key=lambda m: m.stat().st_mtime, reverse=True):
                ended = datetime.datetime.fromtimestamp(m.stat().st_mtime)
                _err(f"  {m.parts[-3]}  {ended:%Y-%m-%d %H:%M}")
            if "EVADERSIM_COMPLETION" not in os.environ:
                shell = "zsh" if os.environ.get("SHELL", "").endswith("zsh") else "bash"
                _err(f"tab completion: evadersim completion install {shell}")
            raise SystemExit(2)
    if not found:
        _err(
            f"no finished bag for {raw!r}" if raw else f"no finished bag in {results_dir / 'runs'}"
        )
        raise SystemExit(2)
    return max(found, key=lambda m: m.stat().st_mtime).parent


def _install_completion(shell: str) -> None:
    filename = f"evadersim.{shell}"
    source = files("evadersim_py").joinpath("completions", filename)
    if shell == "bash":
        user_dir = os.environ.get("BASH_COMPLETION_USER_DIR")
        data_home = Path(os.environ.get("XDG_DATA_HOME") or str(Path.home() / ".local/share"))
        root = Path(user_dir) if user_dir else data_home / "bash-completion"
        destination = root / "completions" / "evadersim"
    else:
        destination = Path.home() / ".zfunc" / "_evadersim"
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(source.read_text(encoding="utf-8"), encoding="utf-8")
    sys.stdout.write(f"installed {shell} completion: {destination}\n")
    if shell == "zsh":
        sys.stdout.write("Add 'fpath=(~/.zfunc $fpath)' before compinit in ~/.zshrc.\n")


def _completion_runs(results_dir: Path) -> None:
    metadata = (results_dir / "runs").glob("*/*/metadata.yaml")
    runs = sorted(metadata, key=lambda path: path.stat().st_mtime, reverse=True)
    for path in runs:
        sys.stdout.write(f"{path.parts[-3]}\n")


def _cmd_play(paths: SimPaths, ns: argparse.Namespace) -> None:
    """Replay one bag through the companion nodes in a one-off container on ROS domain 12."""
    _require_companion_image()
    bag = _find_bag(paths.results_dir, ns.bag)
    repo = paths.repo_root
    src = repo / "ros" / "src"
    evader_py_src = repo / "evader-py"
    mounts = [f"{src}:/ws/ros/src:ro", f"{evader_py_src}:/ws/evader-py:ro"]
    launch = ["bag:=/bag"]
    if ns.params:
        raw_params = Path(ns.params)
        params = raw_params.resolve() if raw_params.is_absolute() else (repo / raw_params).resolve()
        if not params.is_file() or not params.is_relative_to(repo.resolve()):
            _err(f"params file must be an existing file under {repo}: {ns.params}")
            raise SystemExit(2)
        mounts.append(f"{params}:/replay/params.yaml:ro")
        launch.append("params:=/replay/params.yaml")
    for arg in ("nodes", "rover_model"):
        if getattr(ns, arg):
            launch.append(f"{arg}:={getattr(ns, arg)}")
    # rosbag2 unzips a .mcap.zstd beside itself, so play a copy and never write the source run.
    # The copy sits under results_dir because Docker Desktop shares it (not the macOS temp folder).
    out_dir = paths.results_dir / "play" / datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    bag_copy = out_dir / "input"
    sys.stdout.write(f"play: copying {bag}\n")
    out_dir.mkdir(parents=True)
    try:
        shutil.copytree(bag, bag_copy)
        argv = ["docker", "run", "--rm", "--name", "evadersim-play", "-p", _PLAY_PORT]
        argv += ["-e", f"ROS_DOMAIN_ID={_PLAY_DOMAIN}", "-e", "FASTDDS_BUILTIN_TRANSPORTS=UDPv4"]
        for mount in [*mounts, f"{bag_copy}:/bag"]:
            argv += ["-v", mount]
        argv += ["evader:ros", "ros2", "launch", "evader_companion", "play.launch.py"]
        sys.stdout.write(f"play: {bag}\n")
        status = subprocess.run([*argv, *launch], check=False).returncode
    finally:
        shutil.rmtree(out_dir, ignore_errors=True)
    raise SystemExit(status)


def _cmd_attach(_paths: SimPaths, ns: argparse.Namespace) -> None:
    entries = _docker_ps(
        "label=com.docker.compose.service=companion",
        "label=com.docker.compose.project=sim",
        "label=com.docker.compose.oneoff=False",
    )
    rest = list(ns.rest)
    if rest:
        matched = [e for e in entries if rest[0] in (e[0], e[0][:12], e[1])]
        if matched:
            entries, rest = matched, rest[1:]
    if len(entries) != 1:
        _err(
            "no companion is running. Start one with: evadersim sim"
            if not entries
            else "more than one companion is running; pass a name."
        )
        raise SystemExit(1)
    is_tty = sys.stdin.isatty()
    if not rest:
        if not is_tty:
            _err("companion shell needs a terminal")
            raise SystemExit(1)
        _exec(
            ["docker", "exec", "-it", entries[0][0], "bash", "-c", f"{_ROS_SOURCE} && exec bash -i"]
        )
        return
    _exec(
        [
            "docker",
            "exec",
            "-it" if is_tty else "-i",
            entries[0][0],
            "bash",
            "-c",
            f'{_ROS_SOURCE} && exec "$@"',
            "bash",
            *rest,
        ]
    )


def _run_quiet(argv: Sequence[str]) -> str:
    res = subprocess.run(argv, capture_output=True, text=True, check=False)
    if res.returncode != 0:
        if res.stderr:
            sys.stderr.write(res.stderr)
        elif res.stdout:
            sys.stderr.write(res.stdout)
        raise SystemExit(res.returncode)
    return res.stdout


def _cmd_analysis(paths: SimPaths, ns: argparse.Namespace) -> None:
    base = ["docker", "compose", "-p", "sim-analysis", "--profile", "analysis"]
    if ns.action == "start":
        import webbrowser
        from urllib.parse import urlsplit, urlunsplit

        _run_quiet([*base, "up", "-d", "--wait", "jupyter", "latex"])
        out = _run_quiet([*base, "exec", "-T", "jupyter", "jupyter", "server", "list"])
        for line in out.splitlines():
            url = line.split(" :: ", 1)[0].strip()
            if url.startswith("http"):
                parts = urlsplit(url)
                netloc = f"127.0.0.1:{parts.port}" if parts.port else "127.0.0.1"
                parts = parts._replace(netloc=netloc)
                jupyter = urlunsplit(parts)
                sys.stdout.write(f"Right click this link to open jupyter:  {jupyter}\n")
                if not ns.no_browser:
                    webbrowser.open(jupyter)
                return
        return
    if ns.action == "stop":
        _run_quiet([*base, "rm", "-sf", "jupyter", "latex"])
        return
    if ns.action == "log":
        _exec([*base, "logs", "-f", *ns.services])

    nb_dir = paths.repo_root / "analysis" / "notebooks"
    targets = [
        f"/ws/analysis/notebooks/{Path(p).name}"
        for p in (ns.notebooks or sorted(nb_dir.glob("*.ipynb")))
    ]
    if not targets:
        _err(f"no notebooks found in {nb_dir}")
        raise SystemExit(1)
    out_dir = ns.out or "/ws/analysis/notebooks/build"
    extra = (["--execute"] if ns.execute else []) + ["--output-dir", out_dir]
    _exec(
        [
            *base,
            "run",
            "--rm",
            "--no-deps",
            "jupyter",
            "jupyter",
            "nbconvert",
            "--to",
            ns.format,
            *extra,
            *targets,
        ]
    )


def _cmd_stop(paths: SimPaths, _ns: argparse.Namespace) -> None:
    _close_foxglove()
    subprocess.run(
        ["docker", "compose", "-p", "sim", "stop", "companion"],
        cwd=paths.compose_dir,
        check=False,
    )
    subprocess.run(
        [
            "docker",
            "compose",
            "-p",
            "sim",
            *_compose_profile_args(paths.compose_dir),
            "down",
            "--remove-orphans",
        ],
        cwd=paths.compose_dir,
        check=True,
    )
    profiles = _compose_profile_args(paths.compose_dir)
    left = _compose_lines(paths.compose_dir, *profiles, "ps", "-a", "--format", "{{.Name}}")
    label = "label=com.docker.compose.project=sim"
    nets = ["docker", "network", "ls", "--filter", label, "--format", "{{.Name}}"]
    left += tuple(subprocess.run(nets, capture_output=True, text=True, check=True).stdout.split())
    if left:
        _err(f"stop: left behind: {', '.join(left)}")
        raise SystemExit(1)


def _cmd_ardupilot(paths: SimPaths, ns: argparse.Namespace) -> None:
    from evadersim_py.ardupilot import build_docker_args, test_docker_args, update_fork_base

    repo = paths.repo_root
    if ns.action == "build":
        _exec(build_docker_args(repo, ns.target, no_cache=ns.no_cache))
    elif ns.action == "test":
        _exec(test_docker_args(ns.test_args))
    elif ns.action == "update":
        patch_dir = update_fork_base(
            Path(ns.repo),
            ns.base,
            ns.new_ref,
            upstream_url=ns.upstream,
        )
        sys.stdout.write(
            f"Updated {ns.repo} onto {ns.new_ref} (patches saved in {patch_dir}).\n"
            "Push your branch and update ARDUPILOT_REF in ardupilot.lock.\n"
        )


def _cmd_unoq(paths: SimPaths, ns: argparse.Namespace) -> None:
    from evadersim_py import unoq

    if ns.action == "deploy":
        unoq.deploy(
            paths.repo_root,
            host=ns.host,
            remote_dir=ns.remote_dir,
            code_only=ns.code_only,
            no_cache=ns.no_cache,
        )
    elif ns.action == "start":
        unoq.start(
            paths.repo_root,
            host=ns.host,
            remote_dir=ns.remote_dir,
            sim_host=ns.sim_host,
            debug=ns.debug,
        )
    elif ns.action == "stop":
        unoq.stop(host=ns.host, remote_dir=ns.remote_dir)
    elif ns.action == "log":
        _exec(unoq.log_argv(ns.host, ns.remote_dir, list(ns.services)))
    elif ns.action == "status":
        _exec(unoq.status_argv(ns.host))


def _add_validate_flags(p: argparse.ArgumentParser) -> None:
    p.add_argument("--no-cache", action="store_true", help="Build the images without the cache.")
    _add_start_flags(p)


def _add_pin_flags(p: argparse.ArgumentParser) -> None:
    p.add_argument("--rover-model", default=None, metavar="NAME", help="Rover URDF/model name.")
    p.add_argument("--heavy", action="store_true", help="Use rover_heavy.")
    p.add_argument(
        "--world",
        default=None,
        metavar="FILE",
        help="Installed world SDF, e.g. assets/worlds/air_ground.sdf (or name in sweep).",
    )
    p.add_argument("--off-road", action="store_true", help="Use offroad_drive world.")
    p.add_argument(
        "--lighting", choices=LIGHTING_PRESETS, default=None, help="World lighting preset."
    )
    p.add_argument(
        "--adversaries",
        type=int,
        default=None,
        metavar="N",
        help="Number of pure-pursuit lead adversaries to spawn.",
    )


def _add_start_flags(p: argparse.ArgumentParser) -> None:
    _add_pin_flags(p)
    p.add_argument("--rover-north", default="3", help="Initial rover north position (m).")
    p.add_argument("--rover-east", default="0", help="Initial rover east position (m).")
    p.add_argument("--rover-heading", default="0", help="Initial rover heading (deg).")


def _add_sweep_flags(p: argparse.ArgumentParser) -> None:
    _add_pin_flags(p)
    p.add_argument("--shapes", nargs="+", default=list(SWEEP_SHAPES), choices=SWEEP_SHAPES)
    p.add_argument("--sizes", nargs="+", default=list(SWEEP_SIZES), choices=list(SWEEP_SIZES))
    p.add_argument("--speeds", nargs="+", default=list(SWEEP_SPEEDS), choices=list(SWEEP_SPEEDS))
    p.add_argument("--seeds", type=int, default=1)
    p.add_argument(
        "--rover-models", nargs="+", default=[SWEEP_ROVER_MODELS[0]], choices=SWEEP_ROVER_MODELS
    )
    p.add_argument("--worlds", nargs="+", default=[SWEEP_WORLDS[0]], choices=SWEEP_WORLDS)
    p.add_argument("--lightings", nargs="+", choices=LIGHTING_PRESETS, default=None)
    p.add_argument("--overnight", action="store_true")
    p.add_argument("--shuffle", action="store_true")
    p.add_argument("--shuffle-seed", type=int, default=None)
    p.add_argument("--dry-run", action="store_true")


def _add_play_flags(p: argparse.ArgumentParser) -> None:
    p.add_argument(
        "bag",
        nargs="?",
        default="",
        type=_path_arg,
        help="Start of a run id, or a path to a run or bag. Default is the newest finished run.",
    )
    p.add_argument(
        "--nodes",
        default=None,
        help="Comma-separated slots to start. Default is the launch file's.",
    )
    p.add_argument(
        "--params",
        default=None,
        type=_path_arg,
        help="YAML overlay under the repository, appended to each live node.",
    )
    p.add_argument("--rover-model", default=None)


def _add_analysis_subcommands(nb: argparse.ArgumentParser) -> None:
    nb_sub = nb.add_subparsers(dest="action", required=True)
    nb_start = nb_sub.add_parser("start", help="Start Jupyter and the live LaTeX build.")
    nb_start.add_argument(
        "--no-browser", action="store_true", help="Do not open Jupyter in the browser."
    )
    nb_sub.add_parser("stop", help="Stop Jupyter and the live LaTeX build.")
    nb_log = nb_sub.add_parser("log", help="Follow Jupyter and LaTeX build logs.")
    nb_log.add_argument("services", nargs="*", help="jupyter, latex (default: both).")
    nb_exp = nb_sub.add_parser("export", help="Export notebooks via nbconvert.")
    nb_exp.add_argument("--format", choices=("html", "pdf"), default="html")
    nb_exp.add_argument("--execute", action="store_true")
    nb_exp.add_argument("--out", default=None, metavar="DIR")
    nb_exp.add_argument("notebooks", nargs="*")


def _add_ardupilot_subcommands(ap: argparse.ArgumentParser) -> None:
    from evadersim_py.ardupilot import FIRMWARE_TARGETS, UPSTREAM_ARDUPILOT_REPO

    ap_sub = ap.add_subparsers(dest="action", required=True)
    ap_build = ap_sub.add_parser(
        "build",
        help="Compile copter, rover, or both SITL targets into evader:sitl.",
    )
    ap_build.add_argument(
        "target",
        nargs="?",
        default="all",
        choices=FIRMWARE_TARGETS,
        help="Vehicle target to compile via waf (default: all).",
    )
    ap_build.add_argument("--no-cache", action="store_true", help="Build without Docker cache.")

    ap_test = ap_sub.add_parser(
        "test",
        help="Run ArduPilot autotest inside evader:sitl.",
    )
    ap_test.add_argument(
        "test_args",
        nargs=argparse.REMAINDER,
        help="Arguments forwarded to Tools/autotest/autotest.py.",
    )

    ap_update = ap_sub.add_parser(
        "update",
        help="Update a local ArduPilot fork onto a new upstream ref via patches.",
    )
    ap_update.add_argument("base", help="Current upstream base commit/tag in the fork.")
    ap_update.add_argument("new_ref", help="New upstream commit/tag to update onto.")
    ap_update.add_argument(
        "--repo",
        default=".",
        type=_path_arg,
        metavar="PATH",
        help="Path to the local ArduPilot fork checkout (default: current directory).",
    )
    ap_update.add_argument(
        "--upstream",
        default=UPSTREAM_ARDUPILOT_REPO,
        metavar="URL",
        help=f"Upstream ArduPilot git URL (default: {UPSTREAM_ARDUPILOT_REPO}).",
    )


def _add_unoq_subcommands(uq: argparse.ArgumentParser) -> None:
    from evadersim_py.unoq import default_host, default_remote_dir

    uq.add_argument(
        "--host",
        default=default_host(),
        metavar="USER@HOST",
        help="SSH destination for the UNO Q (default: EVADER_UNOQ_HOST or arduino@Dyson-UnoQ-0.local).",
    )
    uq.add_argument(
        "--remote-dir",
        default=default_remote_dir(),
        metavar="DIR",
        help="Workspace directory on the UNO Q (default: EVADER_UNOQ_DIR or ~/evader).",
    )
    uq_sub = uq.add_subparsers(dest="action", required=True)

    uq_deploy = uq_sub.add_parser(
        "deploy", help="Build + stream evader:ros-headless and rsync code to the UNO Q."
    )
    uq_deploy.add_argument(
        "--code-only",
        action="store_true",
        help="Skip image build/stream and only rsync ros/src, HITL config, and evader-py.",
    )
    uq_deploy.add_argument("--no-cache", action="store_true", help="Build without Docker cache.")

    uq_start = uq_sub.add_parser("start", help="Start the UNO Q companion stack.")
    uq_start.add_argument(
        "--sim-host",
        default=None,
        metavar="IP",
        help="Sim host LAN IP for UNO Q to connect to (default: auto-detected).",
    )
    uq_start.add_argument(
        "--debug",
        action="store_true",
        help="Set EVADER_DEBUG=true on the UNO Q.",
    )

    uq_sub.add_parser("stop", help="Stop the UNO Q companion stack.")

    uq_log = uq_sub.add_parser("log", help="Follow companion_hitl logs on the UNO Q.")
    uq_log.add_argument("services", nargs="*", help="companion, zenoh (default: both).")

    uq_sub.add_parser("status", help="Show memory and Docker container stats on the UNO Q.")


def build_parser(build_services: Sequence[str] = ()) -> argparse.ArgumentParser:
    """Build the ``evadersim`` argument parser."""
    parser = argparse.ArgumentParser(
        prog="evadersim", description="Drive the Gazebo SITL simulation stack."
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("build", help="Build compose images; naming a service skips the cache.")
    if build_services:
        p.add_argument(
            "services",
            nargs="*",
            choices=(*build_services, "all"),
            metavar="SERVICE",
            help=f"Services to build: {', '.join(build_services)}, or 'all' (default: all).",
        )
    else:
        p.add_argument(
            "services",
            nargs="*",
            metavar="SERVICE",
            help="Services to build (default or 'all': all).",
        )
    p.set_defaults(func=_cmd_build)

    p = sub.add_parser("sim", help="Start the browser session in the background.")
    _add_start_flags(p)
    p.add_argument(
        "--debug",
        action="store_true",
        help="Start debug nodes (bore_debug_view, foxglove_debug, foxglove_bridge).",
    )
    p.add_argument(
        "-d",
        "--detach",
        action="store_true",
        help="Return once the stack is healthy: no browser, no logs. Fails if it is not.",
    )
    p.add_argument(
        "--hitl",
        action="store_true",
        help="Run the companion_hitl host profile (exposes SITL/Zenoh/Foxglove for a remote companion).",
    )
    p.add_argument(
        "compose_args", nargs="*", help="Extra arguments passed to docker compose up (after --)."
    )
    p.set_defaults(func=_cmd_sim)

    p = sub.add_parser("log", help="Follow compose logs for the running session.")
    p.add_argument("services", nargs="*", help="Services to follow (default: all).")
    p.set_defaults(func=_cmd_log)

    p = sub.add_parser(
        "status", help="Show latest sweep summary (use -v/--verbose for full diagnostics)."
    )
    p.add_argument(
        "-v",
        "--verbose",
        action="store_true",
        help="Show Docker, recent runs, sweep log tail, and replay details.",
    )
    p.add_argument(
        "--all",
        action="store_true",
        dest="show_all",
        help="Show all failing cases and entries without truncation.",
    )
    p.add_argument(
        "--tail",
        type=int,
        default=None,
        help="Max items to show in truncated lists (default: 20 failures, 5 in verbose).",
    )
    p.set_defaults(func=_cmd_status)

    p = sub.add_parser("validate", help="Run one validation procedure on a fresh stack.")
    p.add_argument("procedure", choices=_VALIDATE_CHOICES, help="Procedure to run.")
    _add_validate_flags(p)
    p.set_defaults(func=_cmd_validate)

    p = sub.add_parser("evaluate", help="Post-process a run against assets/criteria.json.")
    p.add_argument("run", nargs="?", default="", type=_path_arg, help="Run ID or directory.")
    p.set_defaults(func=_cmd_evaluate)

    p = sub.add_parser(
        "extract",
        help="Scan sim/runs and write sim/replays/runs/<id>.h5 for each closed bag.",
    )
    p.set_defaults(func=_cmd_extract)
    p.add_argument(
        "--force",
        action="store_true",
        default=False,
        help="Re-extract runs even if their .h5 file already exists.",
    )

    p = sub.add_parser("sweep", help="Run the closed-path track grid.")
    _add_sweep_flags(p)
    p.set_defaults(func=_cmd_sweep)

    p = sub.add_parser(
        "attach", help="Open a ROS 2 shell or run a command in the running companion."
    )
    p.add_argument("rest", nargs=argparse.REMAINDER, help="[name] [command...]")
    p.set_defaults(func=_cmd_attach)

    p = sub.add_parser("play", help="Replay a MCAP bag in a one-off companion container.")
    _add_play_flags(p)
    p.set_defaults(func=_cmd_play)

    nb = sub.add_parser(
        "analysis", help="Start or stop Jupyter and the LaTeX build, or export notebooks."
    )
    _add_analysis_subcommands(nb)
    nb.set_defaults(func=_cmd_analysis)

    ap = sub.add_parser("ardupilot", help="Build, test, or update ArduPilot SITL firmware.")
    _add_ardupilot_subcommands(ap)
    ap.set_defaults(func=_cmd_ardupilot)

    uq = sub.add_parser(
        "unoQ",
        aliases=["unoq"],
        help="Deploy, start, stop, or inspect the companion_hitl stack on an Arduino UNO Q.",
    )
    _add_unoq_subcommands(uq)
    uq.set_defaults(func=_cmd_unoq)

    p = sub.add_parser("stop", aliases=["down"], help="Stop the stack.")
    p.set_defaults(func=_cmd_stop)
    _add_clean_subcommand(sub)

    p = sub.add_parser("completion", help="Install shell tab completion.")
    completion = p.add_subparsers(dest="completion_action", required=True)
    completion.add_parser("runs", help=argparse.SUPPRESS)
    install = completion.add_parser("install", help="Install shell completion for this user.")
    install.add_argument("shell", choices=("bash", "zsh"))
    return parser


def _add_clean_subcommand(sub: argparse._SubParsersAction[argparse.ArgumentParser]) -> None:
    p = sub.add_parser("clean", help="Remove recorded bags and HDF5 replay data.")
    p.add_argument(
        "--dry-run",
        action="store_true",
        help="List entries that would be removed without deleting them.",
    )
    p.set_defaults(func=_cmd_clean)


def _cmd_clean(paths: SimPaths, args: argparse.Namespace) -> int:
    """Remove recorded bags and HDF5 replay data under ``sim/runs`` and ``sim/replays``."""
    results_dir = paths.results_dir
    targets = [results_dir / "runs", results_dir / "replays"]
    removed = 0
    for directory in targets:
        if not directory.is_dir():
            continue
        for entry in sorted(directory.iterdir()):
            if args.dry_run:
                sys.stdout.write(f"would remove {entry}\n")
            elif entry.is_dir():
                shutil.rmtree(entry)
            else:
                entry.unlink()
            removed += 1
    if not removed:
        sys.stdout.write("nothing to clean\n")
    elif not args.dry_run:
        sys.stdout.write(f"removed {removed} item(s) from sim/runs and sim/replays\n")
    return 0


def main(argv: Sequence[str] | None = None) -> None:
    """Run the ``evadersim`` CLI."""
    args = sys.argv[1:] if argv is None else list(argv)
    build_services: tuple[str, ...] = ()
    if args and args[0] == "build":
        build_services = _compose_services(sim_paths().compose_dir)
    ns = build_parser(build_services=build_services).parse_args(args)
    if ns.command == "completion":
        if ns.completion_action == "install":
            _install_completion(ns.shell)
        else:
            _completion_runs(sim_paths().results_dir)
        return
    paths = sim_paths()
    os.environ[RESULTS_DIR_ENV] = str(paths.results_dir.resolve())
    os.chdir(paths.compose_dir)
    os.environ.setdefault("USERNAME", getpass.getuser())
    os.environ.setdefault("USER_UID", str(os.getuid()))
    os.environ.setdefault("USER_GID", str(os.getgid()))
    if ns.command != "evaluate":
        _require_docker(ns.command)
    try:
        ns.func(paths, ns)
    except KeyboardInterrupt:
        sys.stderr.write("evadersim: interrupted\n")
        raise SystemExit(130) from None


if __name__ == "__main__":
    main()
