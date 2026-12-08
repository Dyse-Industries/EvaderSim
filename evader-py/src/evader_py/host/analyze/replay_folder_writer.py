"""Write P1 replay_folder artifacts (structured layout + compatibility files)."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

from evader_py.host.descriptors import write_descriptors_dir


def write_json(path: Path, payload: Any) -> None:
    """Write formatted JSON to ``path``."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2) + "\n")


def write_jsonl(path: Path, rows: list[dict[str, Any]]) -> None:
    """Write newline-delimited JSON rows to ``path``."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w") as handle:
        for row in rows:
            handle.write(json.dumps(row) + "\n")


def series_file(run_dir: Path, filename: str) -> Path:
    """Resolve ``series/<filename>`` first, falling back to legacy ``<filename>``."""
    nested = run_dir / "series" / filename
    if nested.is_file():
        return nested
    return run_dir / filename


def write_replay_folder(  # noqa: PLR0913
    dest: Path,
    *,
    source: dict[str, Any],
    params: dict[str, Any],
    series: dict[str, list[dict[str, Any]]],
    noise: dict[str, Any],
    metrics: dict[str, Any],
    manifest: dict[str, Any] | None = None,
    descriptors: dict[str, dict[str, Any]] | None = None,
    model_stats: dict[str, dict[str, Any]] | None = None,
    mission_stats: dict[str, Any] | None = None,
) -> None:
    """Write structured P1 run artifacts under ``dest``."""
    dest.mkdir(parents=True, exist_ok=True)
    write_json(dest / "source.json", source)
    if manifest is not None:
        write_json(dest / "manifest.json", manifest)
    if descriptors is not None:
        write_descriptors_dir(dest / "models", descriptors)
    if model_stats is not None:
        for name, stats in model_stats.items():
            write_json(dest / "stats" / "models" / f"{name}.json", stats)
    if mission_stats is not None:
        write_json(dest / "stats" / "mission.json", mission_stats)

    series_dir = dest / "series"
    write_jsonl(series_dir / "inputs.jsonl", series["inputs"])
    write_jsonl(series_dir / "observations.jsonl", series["observations"])
    write_jsonl(series_dir / "estimates.jsonl", series["estimates"])
    write_jsonl(series_dir / "truth.jsonl", series["truth"])
    if "live_estimates" in series:
        # What the node published (/ugv/odom), next to the replay's estimates.jsonl.
        write_jsonl(series_dir / "live_estimates.jsonl", series["live_estimates"])

    # params/noise/metrics live under models/ and stats/; keep args for call-site stability.
    _ = (params, noise, metrics)

    # Clear any stale quarantine marker from an earlier failed attempt in the same folder.
    (dest / "quarantine.json").unlink(missing_ok=True)


def _finite_or_none(value: float | None) -> float | None:
    """Return ``value`` when finite, otherwise ``None``."""
    if value is None:
        return None
    val = float(value)
    return val if math.isfinite(val) else None
