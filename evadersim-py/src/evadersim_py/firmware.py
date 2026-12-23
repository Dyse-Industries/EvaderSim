"""ArduPilot 4.7+ lock parsing and Docker build args."""

from __future__ import annotations

from pathlib import Path

FIRMWARE_TARGETS = ("copter", "rover", "all")


def resolve_waf_targets(target: str) -> tuple[str, ...]:
    """Expand ``copter``, ``rover``, or ``all`` into ``waf`` build targets."""
    if target == "all":
        return ("rover", "copter")
    if target in ("copter", "rover"):
        return (target,)
    raise ValueError(f"unknown firmware target: {target!r}")


def parse_lock(lock_path: Path) -> tuple[str, str]:
    """Read ``(repo_url, commit_ref)`` from ``firmware/ardupilot.lock``."""
    values: dict[str, str] = {}
    for raw in lock_path.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        key, sep, val = line.partition("=")
        if not sep:
            raise ValueError(f"invalid line in {lock_path}: {raw!r}")
        values[key.strip()] = val.strip()
    repo = values.get("ARDUPILOT_REPO", "")
    ref = values.get("ARDUPILOT_REF", "")
    if not repo or not ref:
        raise ValueError(f"{lock_path} must define ARDUPILOT_REPO and ARDUPILOT_REF")
    return repo, ref


def build_docker_args(repo_root: Path, target: str, *, no_cache: bool = False) -> list[str]:
    """Construct the ``docker build`` argv for compiling SITL firmware."""
    waf_targets = " ".join(resolve_waf_targets(target))
    repo, ref = parse_lock(repo_root / "firmware" / "ardupilot.lock")
    argv = [
        "docker",
        "build",
        "-f",
        str(repo_root / "sim" / "docker" / "Dockerfile"),
        "--target",
        "sitl",
        "--build-arg",
        f"ARDUPILOT_REPO={repo}",
        "--build-arg",
        f"ARDUPILOT_REF={ref}",
        "--build-arg",
        f"FIRMWARE_TARGETS={waf_targets}",
        "-t",
        "evader:sitl",
    ]
    if no_cache:
        argv.append("--no-cache")
    argv.append(str(repo_root))
    return argv
