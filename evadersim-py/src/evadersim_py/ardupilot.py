"""Patch-based base updates for a local ArduPilot fork."""

from __future__ import annotations

import subprocess
import tempfile
from pathlib import Path

UPSTREAM_ARDUPILOT_REPO = "https://github.com/ArduPilot/ardupilot.git"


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
