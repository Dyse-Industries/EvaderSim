"""One process for Gazebo, both SITL binaries, truth, controls, and serial 0."""

from __future__ import annotations

import logging
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

from evadersim_py.gz.adversaries import load_adversaries
from evadersim_py.gz.startup import (
    boot,
    gz_world_up,
    spawn,
    spawn_adversaries,
    wait_for,
    world_from_env,
)
from evadersim_py.paths import (
    CONTAINER_ASSETS,
    GZ_WORLD_LIGHTING,
    RUN_ID,
    require_run_directory,
)

log = logging.getLogger(__name__)

_PARAM_DIR = "/ardupilot/Tools/autotest/default_params"
_LIGHTING = frozenset({"cave", "normal", "ultra-bright"})


def _popen(
    run: Path,
    logs: list[Any],
    children: list[Any],
    args: list[str],
    log_name: str,
    cwd: Path | None = None,
) -> None:
    handle = (run / log_name).open("w", encoding="utf-8")
    logs.append(handle)
    children.append(subprocess.Popen(args, cwd=cwd, stdout=handle, stderr=subprocess.STDOUT))


def _start_gz(
    run: Path,
    logs: list[Any],
    children: list[Any],
    world_file: str,
    world_name: str,
    adversaries: tuple[dict[str, Any], ...] = (),
) -> bool:
    _popen(
        run,
        logs,
        children,
        ["gz", "sim", "-s", "-r", "-v1", "--headless-rendering", world_file],
        "gz.log",
    )
    if wait_for(lambda: gz_world_up(world_name), 90):
        for vehicle in ("quad", "rover"):
            log.info("%s", spawn(vehicle) or f"<{vehicle}: no gz reply>")
        for spec, reply in zip(
            adversaries, spawn_adversaries(world_name, adversaries), strict=True
        ):
            log.info("%s", reply or f"<{spec['name']}: no gz reply>")
        return True
    log.error("Gazebo world did not come up")
    return False


def _start_sitl(run: Path, logs: list[Any], children: list[Any]) -> None:
    (run / "copter").mkdir(exist_ok=True)
    (run / "rover").mkdir(exist_ok=True)
    _popen(
        run,
        logs,
        children,
        _sitl(
            "/ardupilot/build/sitl/bin/arducopter",
            "-I0",
            ",".join(
                (
                    f"{_PARAM_DIR}/copter.parm",
                    f"{_PARAM_DIR}/gazebo-iris.parm",
                    f"{CONTAINER_ASSETS}/params/uav.parm",
                    f"{CONTAINER_ASSETS}/params/sitl_nolog.parm",
                )
            ),
        ),
        "copter.log",
        run / "copter",
    )
    _popen(
        run,
        logs,
        children,
        _sitl(
            "/ardupilot/build/sitl/bin/ardurover",
            "-I1",
            ",".join(
                (
                    f"{_PARAM_DIR}/rover.parm",
                    f"{CONTAINER_ASSETS}/params/ugv.parm",
                    f"{CONTAINER_ASSETS}/params/ugv_sim.parm",
                    f"{CONTAINER_ASSETS}/params/sitl_nolog.parm",
                )
            ),
        ),
        "rover.log",
        run / "rover",
    )


def _start_helpers(
    run: Path,
    logs: list[Any],
    children: list[Any],
    world_name: str,
    adversaries: tuple[dict[str, Any], ...] = (),
) -> None:
    stamp = os.environ.get(RUN_ID, "").strip() or time.strftime("%Y-%m-%d_%H-%M-%S")
    truth_name = f"truth_{stamp}.jsonl"
    link = run / "truth.jsonl"
    if link.is_symlink() or link.exists():
        link.unlink()
    link.symlink_to(truth_name)
    models = ",".join(("rover", "quad", *(str(s["name"]) for s in adversaries)))
    _popen(
        run,
        logs,
        children,
        [
            "python",
            "-m",
            "evadersim_py.gz.truth_logger",
            "--world",
            world_name,
            "--models",
            models,
            "--out",
            str(run / truth_name),
        ],
        "truth.log",
    )
    controls = [
        "python",
        "-m",
        "evadersim_py.gz.world_controls",
        "--world",
        world_name,
        "--port",
        "8091",
    ]
    lighting = os.environ.get(GZ_WORLD_LIGHTING, "")
    if lighting in _LIGHTING:
        controls += ["--lighting", lighting]
    _popen(run, logs, children, controls, "gz_controls.log")
    _popen(
        run,
        logs,
        children,
        ["python", "-m", "evadersim_py.gz.spectator_camera", "--world", world_name],
        "gz_follow_camera.log",
    )
    if adversaries:
        _popen(
            run,
            logs,
            children,
            [
                "python",
                "-m",
                "evadersim_py.gz.adversaries",
                "--world",
                world_name,
                "--scenario",
                str(run / "scenario.json"),
            ],
            "gz_adversaries.log",
        )


def _sitl(binary: str, instance: str, defaults: str) -> list[str]:
    return [binary, "--model", "JSON", instance, "--wipe", "--defaults", defaults]


def main(argv: list[str] | None = None) -> int:
    """Start the sim stack and hold both serial-0 links until a child exits."""
    del argv
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    world_name, world_file = world_from_env()
    run = require_run_directory()
    run.mkdir(parents=True, exist_ok=True)
    ready = run / "stack.ready"
    ready.unlink(missing_ok=True)
    if not Path(world_file).is_file():
        log.error("world file not found: %s", world_file)
        return 1

    children: list[Any] = []
    logs: list[Any] = []
    held: list[Any] = []
    stopped = False

    def shutdown(code: int) -> int:
        nonlocal stopped
        if stopped:
            return code
        stopped = True
        ready.unlink(missing_ok=True)
        if held:
            held[0].close()
        for proc in children:
            if proc.poll() is None:
                proc.terminate()
        for handle in logs:
            handle.close()
        return code

    def _on_signal(signum: int, _frame: Any) -> None:
        raise SystemExit(shutdown(128 + signum))

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)
    adversaries = load_adversaries(run / "scenario.json")
    if not _start_gz(run, logs, children, world_file, world_name, adversaries):
        return shutdown(1)
    _start_sitl(run, logs, children)
    _start_helpers(run, logs, children, world_name, adversaries)
    ports = boot(world_name)
    if ports is None:
        log.error("serial 0 did not come up")
        return shutdown(1)
    held.append(ports)
    ready.write_text("ok\n", encoding="utf-8")
    log.info("sim stack ready")
    while True:
        for proc in children:
            code = proc.poll()
            if code is not None:
                log.error("%s exited %s", proc.args, code)
                return shutdown(code or 1)
        time.sleep(0.5)


if __name__ == "__main__":
    sys.exit(main())
