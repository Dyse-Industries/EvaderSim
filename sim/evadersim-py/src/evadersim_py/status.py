"""Diagnostic status dump forwarding native git, Docker, and sim run output."""

from __future__ import annotations

import subprocess
import sys
from datetime import UTC, datetime
from pathlib import Path

_ERROR_TOKENS = ("ERROR", "Traceback", "died", "ModuleNotFoundError")


def _run_text(cmd: list[str], cwd: Path | None = None, timeout: float = 3.0) -> str:
    try:
        res = subprocess.run(
            cmd, cwd=cwd, capture_output=True, text=True, timeout=timeout, check=False
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        return f"unavailable ({exc})"
    out = res.stdout.strip()
    err = res.stderr.strip()
    if res.returncode != 0:
        return err or out or f"exit {res.returncode}"
    return out or "(none)"


def _iso_mtime(path: Path) -> str:
    return datetime.fromtimestamp(path.stat().st_mtime, tz=UTC).strftime("%Y-%m-%d %H:%M:%SZ")


def _sim_runs(results_dir: Path, tail: int) -> list[str]:
    if not results_dir.is_dir():
        return ["(none)"]
    candidates: list[Path] = []
    for child in results_dir.iterdir():
        if not child.is_dir():
            continue
        if (child / "truth.jsonl").exists() or (child / "companion").is_dir():
            candidates.append(child)
        else:
            candidates.extend(sub for sub in child.iterdir() if sub.is_dir())
    candidates.sort(key=lambda p: p.stat().st_mtime, reverse=True)

    lines: list[str] = []
    for run_dir in candidates[:tail]:
        companion_dir = run_dir / "companion"
        log_file = run_dir / "companion.log"
        if not log_file.is_file():
            log_file = companion_dir / "companion.log"
        bag_count = sum(
            1 for p in run_dir.iterdir() if p.is_dir() and (p / "metadata.yaml").is_file()
        )
        if companion_dir.is_dir():
            bag_count += sum(
                1 for p in companion_dir.iterdir() if p.is_dir() and (p / "metadata.yaml").is_file()
            )
        lines.append(
            f"{run_dir.relative_to(results_dir)}  [{_iso_mtime(run_dir)}]  "
            f"truth={(run_dir / 'truth.jsonl').exists()}  log={log_file.is_file()}  bags={bag_count}"
        )
        if log_file.is_file():
            log_lines = log_file.read_text(encoding="utf-8", errors="replace").splitlines()
            for err in [ln for ln in log_lines if any(tok in ln for tok in _ERROR_TOKENS)][-5:]:
                lines.append(f"  ! {err}")
    return lines or ["(none)"]


def _replays(sim_dir: Path, tail: int) -> list[str]:
    results_dir = sim_dir / "results"
    files = [p for p in sim_dir.rglob("*.jsonl") if results_dir not in p.parents]
    files.sort(key=lambda p: p.stat().st_mtime, reverse=True)
    return [
        f"{p.relative_to(sim_dir)}  ({p.stat().st_size} B, {_iso_mtime(p)})" for p in files[:tail]
    ] or ["(none)"]


def print_status(sim_dir: Path, tail: int = 5) -> None:
    """Print native git, Docker, sim run, and replay status."""
    repo_root = sim_dir.parent
    sections = [
        (
            "Git",
            "\n".join(
                [
                    _run_text(["git", "log", "-1", "--oneline"], cwd=repo_root),
                    _run_text(["git", "status", "-sb"], cwd=repo_root),
                ]
            ),
        ),
        (
            "Docker Containers",
            _run_text(["docker", "compose", "-f", str(sim_dir / "compose.yaml"), "ps", "-a"]),
        ),
        (
            "Docker Images",
            _run_text(
                [
                    "docker",
                    "images",
                    "--filter",
                    "reference=evader*",
                    "--filter",
                    "reference=ardupilot*",
                    "--filter",
                    "reference=gz*",
                ]
            ),
        ),
        (f"Recent Runs (top {tail})", "\n".join(_sim_runs(sim_dir / "results", tail))),
        (f"Replays (top {tail})", "\n".join(_replays(sim_dir, tail))),
    ]
    for title, body in sections:
        sys.stdout.write(f"{title}\n{body}\n\n")
