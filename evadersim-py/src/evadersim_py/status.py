"""Diagnostic status dump forwarding native git, Docker, and sim run output."""

from __future__ import annotations

import json
import subprocess
import sys
from datetime import UTC, datetime
from pathlib import Path

_ERROR_TOKENS = ("ERROR", "Traceback", "died", "ModuleNotFoundError")
_RUN_LOGS = ("gz.log", "copter.log", "rover.log", "truth.log")
_CONTAINER_TOKENS = ("evader", "sim", "companion", "ardupilot", "gz")


def _docker_containers() -> str:
    out = _run_text(
        ["docker", "ps", "-a", "--format", "{{.Names}}\t{{.Image}}\t{{.Status}}\t{{.Ports}}"]
    )
    if out.startswith("unavailable (") or out == "(none)":
        return out
    rows = [ln for ln in out.splitlines() if any(tok in ln.lower() for tok in _CONTAINER_TOKENS)]
    if not rows:
        return "(none)"
    return "\n".join(["NAMES\tIMAGE\tSTATUS\tPORTS", *rows])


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


def _yes_no(present: bool) -> str:
    return "yes" if present else "no"


def _sim_runs(results_dir: Path, tail: int) -> list[str]:
    runs_dir = results_dir / "runs"
    if not runs_dir.is_dir():
        return ["(none)"]
    candidates = [child for child in runs_dir.iterdir() if child.is_dir()]
    candidates.sort(key=lambda p: p.stat().st_mtime, reverse=True)

    lines: list[str] = []
    for run_dir in candidates[:tail]:
        present = [name for name in _RUN_LOGS if (run_dir / name).is_file()]
        has_bag = any(p.is_dir() and (p / "metadata.yaml").is_file() for p in run_dir.iterdir())
        lines.append(
            f"{run_dir.relative_to(results_dir)}  [{_iso_mtime(run_dir)}]  "
            f"truth={_yes_no((run_dir / 'truth.jsonl').exists())}  "
            f"logs={_yes_no(bool(present))}  bags={_yes_no(has_bag)}"
        )
        for name in present:
            log_lines = (run_dir / name).read_text(encoding="utf-8", errors="replace").splitlines()
            errors = [ln for ln in log_lines if any(tok in ln for tok in _ERROR_TOKENS)]
            for err in errors[-5:]:
                lines.append(f"  ! {name}: {err}")
    return lines or ["(none)"]


def _validate_status(results_dir: Path) -> str:
    path = results_dir / "validate.status"
    if not path.is_file():
        return "(none)"
    try:
        raw = json.loads(path.read_text(encoding="utf-8", errors="replace"))
    except (OSError, json.JSONDecodeError):
        return "(none)"
    items = [raw] if isinstance(raw, dict) else (raw if isinstance(raw, list) else [])
    verdicts = [item for item in items if isinstance(item, dict)]
    if not verdicts:
        return "(none)"
    n_pass = sum(1 for v in verdicts if v.get("verdict") == "PASS")
    n_fail = sum(1 for v in verdicts if v.get("verdict") == "FAIL")
    n_err = sum(1 for v in verdicts if v.get("verdict") == "ERROR")
    header = f"validate.status  [{_iso_mtime(path)}]  pass={n_pass}  fail={n_fail}  error={n_err}"
    rows: list[str] = []
    for v in verdicts:
        parts = [
            str(v.get("verdict", "?")),
            str(v.get("test", "?")),
            f"status_code={v.get('status_code', '?')}",
        ]
        if v.get("stopped_at"):
            parts.append(f"stopped_at={v['stopped_at']}")
        if v.get("error"):
            parts.append(f"error={v['error']}")
        if v.get("run"):
            parts.append(f"run={v['run']}")
        rows.append("  ".join(parts))
    return "\n".join([header, *rows])


def _sweep_status(results_dir: Path, tail: int) -> str:
    path = results_dir / "sweep.status"
    if not path.is_file():
        return "(none)"
    lines = [
        ln for ln in path.read_text(encoding="utf-8", errors="replace").splitlines() if ln.strip()
    ]
    if not lines:
        return "(none)"
    ok = sum(1 for ln in lines if " ok " in ln)
    failed = sum(1 for ln in lines if " failed " in ln)
    header = f"sweep.status  [{_iso_mtime(path)}]  ok={ok}  failed={failed}"
    return "\n".join([header, *lines[-tail:]])


def _replays(sim_dir: Path, tail: int) -> list[str]:
    replay_runs = sim_dir / "results" / "replay" / "runs"
    if not replay_runs.is_dir():
        return ["(none)"]
    files = [p for p in replay_runs.glob("*.h5") if p.is_file() and not p.is_symlink()]
    files.sort(key=lambda p: p.stat().st_mtime, reverse=True)
    if not files:
        return ["(none)"]
    header = f"{len(files)} file(s) in results/replay/runs/"
    rows = [
        f"{p.relative_to(sim_dir / 'results')}  ({p.stat().st_size} B, {_iso_mtime(p)})"
        for p in files[:tail]
    ]
    return [header, *rows]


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
        ("Docker stats", _run_text(["docker", "stats", "--no-stream"])),
        (
            "Docker Images",
            _docker_containers(),
        ),
        ("Validation", _validate_status(sim_dir / "results")),
        ("Sweep", _sweep_status(sim_dir / "results", tail)),
        (f"Recent Runs (top {tail})", "\n".join(_sim_runs(sim_dir / "results", tail))),
        (f"Replays (top {tail})", "\n".join(_replays(sim_dir, tail))),
    ]
    for title, body in sections:
        sys.stdout.write(f"{title}\n{body}\n\n")
