"""Write P1 replay_folder artifacts."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any


def write_json(path: Path, payload: Any) -> None:
    """Write formatted JSON to ``path``."""
    path.write_text(json.dumps(payload, indent=2) + "\n")


def write_jsonl(path: Path, rows: list[dict[str, Any]]) -> None:
    """Write newline-delimited JSON rows to ``path``."""
    with path.open("w") as handle:
        for row in rows:
            handle.write(json.dumps(row) + "\n")


def write_replay_folder(
    dest: Path,
    *,
    source: dict[str, Any],
    params: dict[str, Any],
    series: dict[str, list[dict[str, Any]]],
    noise: dict[str, Any],
    metrics: dict[str, Any],
) -> None:
    """Write all P1 replay_folder files at ``dest`` root."""
    dest.mkdir(parents=True, exist_ok=True)
    write_json(dest / "source.json", source)
    write_json(dest / "params.json", params)
    write_jsonl(dest / "inputs.jsonl", series["inputs"])
    write_jsonl(dest / "observations.jsonl", series["observations"])
    write_jsonl(dest / "estimates.jsonl", series["estimates"])
    write_jsonl(dest / "truth.jsonl", series["truth"])
    write_json(dest / "noise.json", noise)
    write_json(dest / "metrics.json", metrics)


def _finite_or_none(value: float | None) -> float | None:
    """Return ``value`` when finite, otherwise ``None``."""
    if value is None:
        return None
    val = float(value)
    return val if math.isfinite(val) else None
