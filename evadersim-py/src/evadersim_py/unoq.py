"""Deploy and control the companion_hitl stack on an Arduino UNO Q over SSH."""

from __future__ import annotations

import contextlib
import os
import shlex
import socket
import subprocess
import sys
from pathlib import Path

DEFAULT_HOST = "arduino@Dyson-UnoQ-0.local"
DEFAULT_REMOTE_DIR = "~/evader"
HEADLESS_IMAGE = "evader:ros-headless"
HITL_COMPOSE = "compose.companion_hitl.yaml"

_RSYNC_EXCLUDES = ("__pycache__", "*.pyc", ".DS_Store", "*.egg-info")
_SYNC_PATHS = ("ros/src", f"ros/{HITL_COMPOSE}", "ros/zenoh_hitl.json5", "evader-py")


def default_host() -> str:
    """Target SSH destination from ``EVADER_UNOQ_HOST`` or the default board hostname."""
    return os.environ.get("EVADER_UNOQ_HOST", DEFAULT_HOST)


def default_remote_dir() -> str:
    """Target workspace directory from ``EVADER_UNOQ_DIR`` or ``~/evader``."""
    return os.environ.get("EVADER_UNOQ_DIR", DEFAULT_REMOTE_DIR)


def detect_sim_host(target_host: str) -> str:
    """Return this machine's LAN IPv4 on the route toward ``target_host``."""
    probe = "192.0.2.1"
    with contextlib.suppress(OSError):
        probe = socket.gethostbyname(target_host.rsplit("@", 1)[-1])
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect((probe, 80))
        return str(sock.getsockname()[0])


def build_headless_args(repo: Path, *, no_cache: bool = False) -> list[str]:
    """Docker build argv for the ARM64 ``companion-headless`` image."""
    argv = [
        "docker",
        "build",
        "--platform",
        "linux/arm64",
        "-f",
        str(repo / "ros" / "docker" / "Dockerfile"),
        "--target",
        "companion-headless",
        "-t",
        HEADLESS_IMAGE,
    ]
    if no_cache:
        argv.append("--no-cache")
    argv.append(str(repo))
    return argv


def rsync_args(host: str, remote_dir: str, *, paths: tuple[str, ...] = _SYNC_PATHS) -> list[str]:
    """Rsync argv mirroring editable companion sources and HITL config to the board."""
    excludes = [f"--exclude={p}" for p in _RSYNC_EXCLUDES]
    return ["rsync", "-azR", "--delete", *excludes, *paths, f"{host}:{remote_dir.rstrip('/')}/"]


def _remote_compose(remote_dir: str, args: str, *, env_prefix: str = "") -> str:
    clean = remote_dir.rstrip("/")
    cd = (
        f"cd ~/{shlex.quote(clean[2:])}/ros"
        if clean.startswith("~/")
        else f"cd {shlex.quote(clean)}/ros"
    )
    prefix = f"{env_prefix} " if env_prefix else ""
    return f"{cd} && {prefix}docker compose -f {HITL_COMPOSE} {args}"


def deploy(
    repo: Path, *, host: str, remote_dir: str, code_only: bool = False, no_cache: bool = False
) -> None:
    """Sync editable code and optionally build + stream ``evader:ros-headless`` to the UNO Q."""
    if not code_only:
        sys.stdout.write(f"unoQ: building {HEADLESS_IMAGE} (linux/arm64)...\n")
        subprocess.run(build_headless_args(repo, no_cache=no_cache), check=True)
        sys.stdout.write(f"unoQ: freeing space on {host} before load...\n")
        subprocess.run(
            [
                "ssh",
                host,
                f"docker rm -f companion_hitl 2>/dev/null || true; "
                f"docker rmi -f {HEADLESS_IMAGE} 2>/dev/null || true; "
                f"docker image prune -f",
            ],
            check=True,
        )
        sys.stdout.write(f"unoQ: streaming {HEADLESS_IMAGE} to {host}...\n")
        save = subprocess.Popen(["docker", "save", HEADLESS_IMAGE], stdout=subprocess.PIPE)
        gzip = subprocess.Popen(["gzip"], stdin=save.stdout, stdout=subprocess.PIPE)
        assert save.stdout is not None and gzip.stdout is not None
        save.stdout.close()
        load = subprocess.Popen(["ssh", host, "docker load"], stdin=gzip.stdout)
        gzip.stdout.close()
        rc = load.wait() or gzip.wait() or save.wait()
        if rc:
            raise subprocess.CalledProcessError(rc, "stream_image")
    sys.stdout.write(f"unoQ: syncing workspace to {host}:{remote_dir}...\n")
    subprocess.run(rsync_args(host, remote_dir), cwd=repo, check=True)


def start(
    repo: Path, *, host: str, remote_dir: str, sim_host: str | None = None, debug: bool = False
) -> None:
    """Sync HITL config, write ``SIM_HOST``, and start the UNO Q companion stack."""
    resolved = sim_host or detect_sim_host(host)
    subprocess.run(
        rsync_args(host, remote_dir, paths=(f"ros/{HITL_COMPOSE}", "ros/zenoh_hitl.json5")),
        cwd=repo,
        check=True,
    )
    env_line = shlex.quote(f"SIM_HOST={resolved}")
    env_prefix = f"EVADER_ROS_DEBUG={'true' if debug else 'false'}"
    remote = (
        f"{_remote_compose(remote_dir, 'up -d --no-build --force-recreate', env_prefix=env_prefix)}"
    )
    cmd = remote.replace(" && ", f" && printf '%s\\n' {env_line} > .env && ", 1)
    sys.stdout.write(f"unoQ: starting companion on {host} (SIM_HOST={resolved})...\n")
    subprocess.run(["ssh", host, cmd], check=True)


def stop(*, host: str, remote_dir: str) -> None:
    """Stop the UNO Q companion stack."""
    subprocess.run(["ssh", host, _remote_compose(remote_dir, "down")], check=True)


def log_argv(host: str, remote_dir: str, services: list[str]) -> list[str]:
    """SSH argv to follow companion logs on the UNO Q."""
    tail = f"logs -f {' '.join(shlex.quote(s) for s in services)}".strip()
    return ["ssh", host, _remote_compose(remote_dir, tail)]


def status_argv(host: str) -> list[str]:
    """SSH argv to print memory and container stats on the UNO Q."""
    return ["ssh", host, "free -h && docker stats --no-stream"]
