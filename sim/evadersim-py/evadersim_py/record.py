"""JSON-lines records."""

import json
from pathlib import Path
from typing import TextIO


def append(f: TextIO, rec: dict[str, object]) -> None:
    """Write one JSON object as a single line and flush it."""
    f.write(json.dumps(rec) + "\n")
    f.flush()


def load(path: str) -> list[dict[str, object]]:
    """Load a JSON-lines file, or return an empty list when the path is missing."""
    src = Path(path)
    if not src.exists():
        return []
    with src.open() as f:
        return [json.loads(line) for line in f if line.strip()]


def rtf_from_truth(path: str | Path, t_wall_start: float, t_wall_end: float) -> dict[str, float]:
    """Real-time factor from truth.jsonl sim span over a measured wall interval.

    ``rtf = (t_sim_end - t_sim_start) / (t_wall_end - t_wall_start)``.
    Raises ``ValueError`` when the file has fewer than two rows or the wall
    span is not positive.
    """
    rows = load(str(path))
    if len(rows) < 2:
        raise ValueError(f"{path}: need at least two truth rows for RTF")
    try:
        t_sim_start = float(rows[0]["sim_time"])  # type: ignore[arg-type]
        t_sim_end = float(rows[-1]["sim_time"])  # type: ignore[arg-type]
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"{path}: missing or invalid sim_time") from exc
    wall = t_wall_end - t_wall_start
    if wall <= 0:
        raise ValueError(f"wall span must be positive, got {wall}")
    sim_span = t_sim_end - t_sim_start
    if sim_span < 0:
        raise ValueError(f"{path}: sim_time went backwards ({t_sim_start} -> {t_sim_end})")
    return {
        "rtf": sim_span / wall,
        "sim_span_s": sim_span,
        "wall_span_s": wall,
        "sim_start": t_sim_start,
        "sim_end": t_sim_end,
    }


def write_json(path: str, obj: dict[str, object]) -> None:
    """Write a JSON object, creating parent directories as needed."""
    dest = Path(path)
    dest.parent.mkdir(parents=True, exist_ok=True)
    with dest.open("w") as f:
        json.dump(obj, f, indent=1)
