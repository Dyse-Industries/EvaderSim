"""ArduPilot 4.7+ lock parsing, Docker build/test args, and patch-based base updates."""

from __future__ import annotations

import subprocess
import tempfile
from pathlib import Path

FIRMWARE_TARGETS = ("copter", "rover", "all")
UPSTREAM_ARDUPILOT_REPO = "https://github.com/ArduPilot/ardupilot.git"


def resolve_waf_targets(target: str) -> tuple[str, ...]:
    """Expand ``copter``, ``rover``, or ``all`` into ``waf`` build targets."""
    if target == "all":
        return ("rover", "copter")
    if target in ("copter", "rover"):
        return (target,)
    raise ValueError(f"unknown firmware target: {target!r}")


def parse_lock(lock_path: Path) -> tuple[str, str]:
    """Read ``(repo_url, commit_ref)`` from ``ardupilot.lock``."""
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
    repo, ref = parse_lock(repo_root / "ardupilot.lock")
    argv = [
        "docker",
        "build",
        "-f",
        str(repo_root / "evadersim-py" / "docker" / "Dockerfile"),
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


def test_docker_args(extra_args: list[str] | tuple[str, ...] = ()) -> list[str]:
    """Construct the ``docker run`` argv for running ArduPilot tests in ``evader:sitl``."""
    return [
        "docker",
        "run",
        "--rm",
        "evader:sitl",
        "Tools/autotest/autotest.py",
        *extra_args,
    ]


def _git(repo_dir: Path, *args: str, check: bool = True) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        ["git", "-C", str(repo_dir), *args],
        text=True,
        capture_output=True,
        check=check,
    )


def update_fork_base(
    fork_dir: Path,
    base_ref: str,
    new_ref: str,
    *,
    upstream_url: str = UPSTREAM_ARDUPILOT_REPO,
) -> Path:
    """Export commits ``base_ref..HEAD`` as patches, move to ``new_ref``, and apply them.

    Returns the temporary patch directory when patches need manual conflict resolution,
    or the directory where patches were written on success (cleaned up only if empty).
    """
    fork_dir = fork_dir.resolve()
    patch_dir = Path(tempfile.mkdtemp(prefix="evadersim-ardupilot-patches-"))
    fmt = _git(fork_dir, "format-patch", "-o", str(patch_dir), f"{base_ref}..HEAD")
    patches = sorted(p for p in patch_dir.glob("*.patch") if p.is_file())
    if fmt.returncode != 0:
        raise RuntimeError(fmt.stderr.strip() or "git format-patch failed")

    # Ensure upstream remote exists or update it.
    remotes = _git(fork_dir, "remote").stdout.splitlines()
    if "upstream" in remotes:
        _git(fork_dir, "remote", "set-url", "upstream", upstream_url)
    else:
        _git(fork_dir, "remote", "add", "upstream", upstream_url)

    _git(fork_dir, "fetch", "--depth", "1", "upstream", new_ref)
    _git(fork_dir, "checkout", "-B", f"evadersim-{new_ref[:12]}", "FETCH_HEAD")

    if patches:
        am = _git(fork_dir, "am", "-3", *(str(p) for p in patches), check=False)
        if am.returncode != 0:
            raise RuntimeError(
                f"patch apply stopped with conflicts in {fork_dir}; "
                f"patches saved in {patch_dir}\n{am.stderr.strip()}"
            )
    return patch_dir
