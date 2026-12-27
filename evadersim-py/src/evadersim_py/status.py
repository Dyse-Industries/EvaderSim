"""Status reporting for the latest sweep, validation, and optional diagnostics."""

from __future__ import annotations

import json
import re
import subprocess
import sys
from dataclasses import dataclass, field
from datetime import UTC, datetime
from pathlib import Path

from evader_py.scenario import Scenario
from evadersim_py.scenario_orchestrator import run_status_code

_ERROR_TOKENS = ("ERROR", "Traceback", "died", "ModuleNotFoundError")
_RUN_LOGS = ("gz.log", "copter.log", "rover.log", "truth.log")
_CONTAINER_TOKENS = ("evader", "sim", "companion", "ardupilot", "gz")
_SWEEP_PREFIX = re.compile(r"^(\d+)/(\d+)\s+(\S+)(?:\s+(.*))?$")
_DEFAULT_FAIL_LIMIT = 20
_DEFAULT_VERBOSE_TAIL = 5


@dataclass
class _SweepSummary:
    mtime: str
    total: int | None = None
    passed: list[str] = field(default_factory=list)
    failed: list[str] = field(default_factory=list)
    dry_run: list[str] = field(default_factory=list)
    inadmissible: list[str] = field(default_factory=list)
    in_progress: str | None = None
    done: bool = False
    lines: list[str] = field(default_factory=list)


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


def _run_outcome(run_dir: Path) -> tuple[str, str, str]:
    """Return ``(verdict, case_name, reason)`` for a single run directory."""
    case_name = run_dir.name[:8]
    scenario_path = run_dir / "scenario.json"
    if scenario_path.is_file():
        try:
            sc = Scenario.from_json(json.loads(scenario_path.read_text(encoding="utf-8")))
            case_name = sc.case_name() or case_name
        except (OSError, json.JSONDecodeError, ValueError, TypeError):
            pass

    run_path = run_dir / "run.json"
    if not run_path.is_file():
        return ("INCOMPLETE", case_name, "")
    try:
        data = json.loads(run_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return ("INCOMPLETE", case_name, "")
    if not isinstance(data, dict):
        return ("INCOMPLETE", case_name, "")

    raw_code = data.get("status_code")
    try:
        code = int(raw_code) if raw_code is not None else run_status_code(data)
    except (TypeError, ValueError):
        code = run_status_code(data)

    if code == 0:
        return ("PASS", case_name, "")
    reason = str(data.get("stopped_at") or data.get("error") or data.get("stage") or "")
    return ("FAIL", case_name, reason)


def _sim_runs(results_dir: Path, limit: int | None) -> list[str]:
    runs_dir = results_dir / "runs"
    if not runs_dir.is_dir():
        return ["(none)"]
    candidates = [child for child in runs_dir.iterdir() if child.is_dir()]
    if not candidates:
        return ["(none)"]
    candidates.sort(key=lambda p: p.stat().st_mtime, reverse=True)

    n_pass = n_fail = n_incomplete = 0
    outcomes: dict[Path, tuple[str, str, str]] = {}
    for run_dir in candidates:
        verdict, case_name, reason = _run_outcome(run_dir)
        outcomes[run_dir] = (verdict, case_name, reason)
        if verdict == "PASS":
            n_pass += 1
        elif verdict == "FAIL":
            n_fail += 1
        else:
            n_incomplete += 1

    header = f"total={len(candidates)}  pass={n_pass}  fail={n_fail}  incomplete={n_incomplete}"
    shown = candidates if limit is None else candidates[:limit]
    lines: list[str] = [header]
    for run_dir in shown:
        verdict, case_name, reason = outcomes[run_dir]
        present = [name for name in _RUN_LOGS if (run_dir / name).is_file()]
        has_bag = any(p.is_dir() and (p / "metadata.yaml").is_file() for p in run_dir.iterdir())
        reason_part = f" ({reason})" if reason else ""
        lines.append(
            f"{verdict:<10}  {case_name}  {run_dir.relative_to(results_dir)}  "
            f"[{_iso_mtime(run_dir)}]{reason_part}  "
            f"truth={_yes_no((run_dir / 'truth.jsonl').exists())}  "
            f"logs={_yes_no(bool(present))}  bags={_yes_no(has_bag)}"
        )
        for name in present:
            log_lines = (run_dir / name).read_text(encoding="utf-8", errors="replace").splitlines()
            errors = [ln for ln in log_lines if any(tok in ln for tok in _ERROR_TOKENS)]
            for err in errors[-5:]:
                lines.append(f"  ! {name}: {err}")
    return lines


def _validate_status(results_dir: Path, *, verbose: bool) -> str | None:
    path = results_dir / "validate.status"
    if not path.is_file():
        return "(none)" if verbose else None
    try:
        raw = json.loads(path.read_text(encoding="utf-8", errors="replace"))
    except (OSError, json.JSONDecodeError):
        return "(none)" if verbose else None
    items = [raw] if isinstance(raw, dict) else (raw if isinstance(raw, list) else [])
    verdicts = [item for item in items if isinstance(item, dict)]
    if not verdicts:
        return "(none)" if verbose else None
    n_pass = sum(1 for v in verdicts if v.get("verdict") == "PASS")
    n_fail = sum(1 for v in verdicts if v.get("verdict") == "FAIL")
    n_err = sum(1 for v in verdicts if v.get("verdict") == "ERROR")
    header = f"validate.status  [{_iso_mtime(path)}]  pass={n_pass}  fail={n_fail}  error={n_err}"
    rows: list[str] = []
    for v in verdicts:
        verdict = str(v.get("verdict", "?"))
        if not verbose and verdict == "PASS":
            continue
        if not verbose:
            reason = v.get("stopped_at") or v.get("error")
            suffix = f"  ({reason})" if reason else ""
            rows.append(f"  {verdict}  {v.get('test', '?')}{suffix}")
            continue
        parts = [
            verdict,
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


def _parse_sweep_status(path: Path) -> _SweepSummary | None:
    if not path.is_file():
        return None
    lines = [
        ln.strip()
        for ln in path.read_text(encoding="utf-8", errors="replace").splitlines()
        if ln.strip()
    ]
    if not lines:
        return None

    summary = _SweepSummary(mtime=_iso_mtime(path), lines=lines)
    last_verb = ""
    last_running: str | None = None
    for ln in lines:
        m = _SWEEP_PREFIX.match(ln)
        if not m:
            continue
        summary.total = int(m.group(2))
        verb = m.group(3)
        rest = (m.group(4) or "").strip()
        last_verb = verb
        if verb == "ok" and rest:
            summary.passed.append(rest.split()[0])
        elif verb == "failed" and rest:
            summary.failed.append(rest.split()[0])
        elif verb == "dry-run" and rest:
            summary.dry_run.append(rest.split()[0])
        elif verb == "inadmissible" and rest:
            summary.inadmissible.append(rest.split(":", 1)[0].strip())
        elif verb == "running" and rest:
            last_running = rest.split()[0]
        elif verb == "done":
            summary.done = True
    if not summary.done and last_verb == "running":
        summary.in_progress = last_running
    return summary


def _format_sweep_status(
    results_dir: Path,
    *,
    fail_limit: int | None,
    verbose: bool,
    tail_limit: int | None,
) -> str:
    summary = _parse_sweep_status(results_dir / "sweep.status")
    if summary is None:
        return "(none)"

    completed = (
        len(summary.passed) + len(summary.failed) + len(summary.dry_run) + len(summary.inadmissible)
    )
    progress = f"{completed}/{summary.total}" if summary.total is not None else str(completed)
    state = "done" if summary.done else "completed"

    counts: list[str] = []
    if summary.dry_run or (summary.inadmissible and not summary.passed and not summary.failed):
        counts.append(f"dry-run={len(summary.dry_run)}")
        counts.append(f"inadmissible={len(summary.inadmissible)}")
    else:
        counts.append(f"pass={len(summary.passed)}")
        counts.append(f"fail={len(summary.failed)}")
        if summary.inadmissible:
            counts.append(f"inadmissible={len(summary.inadmissible)}")

    running_note = f"  (running: {summary.in_progress})" if summary.in_progress else ""
    header = (
        f"sweep.status  [{summary.mtime}]  {progress} {state}  {'  '.join(counts)}{running_note}"
    )

    out = [header]
    failures = [*summary.failed, *summary.inadmissible]
    if failures:
        out.append(f"Failing ({len(failures)}):")
        shown = failures if fail_limit is None else failures[:fail_limit]
        out.extend(f"  {name}" for name in shown)
        hidden = len(failures) - len(shown)
        if hidden > 0:
            out.append(f"  ... {hidden} more (use --all to show all)")

    if verbose:
        raw_tail = summary.lines if tail_limit is None else summary.lines[-tail_limit:]
        if raw_tail:
            out.append("Recent sweep log:")
            out.extend(f"  {ln}" for ln in raw_tail)
    return "\n".join(out)


def _replays(sim_dir: Path, limit: int | None) -> list[str]:
    replay_runs = sim_dir / "results" / "replay" / "runs"
    if not replay_runs.is_dir():
        return ["(none)"]
    files = [p for p in replay_runs.glob("*.h5") if p.is_file() and not p.is_symlink()]
    files.sort(key=lambda p: p.stat().st_mtime, reverse=True)
    if not files:
        return ["(none)"]
    header = f"{len(files)} file(s) in results/replay/runs/"
    shown = files if limit is None else files[:limit]
    rows = [
        f"{p.relative_to(sim_dir / 'results')}  ({p.stat().st_size} B, {_iso_mtime(p)})"
        for p in shown
    ]
    return [header, *rows]


def print_status(
    sim_dir: Path,
    tail: int | None = None,
    *,
    verbose: bool = False,
    show_all: bool = False,
) -> None:
    """Print latest sweep summary by default, or full diagnostics when verbose."""
    results_dir = sim_dir / "results"
    fail_limit = None if show_all else (max(0, tail) if tail is not None else _DEFAULT_FAIL_LIMIT)
    verbose_limit = (
        None if show_all else (max(0, tail) if tail is not None else _DEFAULT_VERBOSE_TAIL)
    )

    sections: list[tuple[str, str]] = [
        (
            "Latest Sweep (results/sweep.status)",
            _format_sweep_status(
                results_dir,
                fail_limit=fail_limit,
                verbose=verbose,
                tail_limit=verbose_limit,
            ),
        )
    ]

    val_body = _validate_status(results_dir, verbose=verbose)
    if val_body is not None:
        sections.append(("Latest Validation (results/validate.status)", val_body))

    if verbose:
        runs_label = (
            "All Runs (results/runs)"
            if verbose_limit is None
            else f"Recent Runs (top {verbose_limit}, results/runs)"
        )
        replays_label = (
            "All Replays (results/replay/runs)"
            if verbose_limit is None
            else f"Replays (top {verbose_limit})"
        )
        sections.extend(
            [
                (
                    "Docker Containers",
                    _run_text(
                        ["docker", "compose", "-f", str(sim_dir / "compose.yaml"), "ps", "-a"]
                    ),
                ),
                ("Docker Stats", _run_text(["docker", "stats", "--no-stream"])),
                ("Related Docker Containers", _docker_containers()),
                (runs_label, "\n".join(_sim_runs(results_dir, verbose_limit))),
                (replays_label, "\n".join(_replays(sim_dir, verbose_limit))),
            ]
        )

    for title, body in sections:
        sys.stdout.write(f"{title}\n{body}\n\n")
