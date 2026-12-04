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


def write_json(path: str, obj: dict[str, object]) -> None:
    """Write a JSON object, creating parent directories as needed."""
    dest = Path(path)
    dest.parent.mkdir(parents=True, exist_ok=True)
    with dest.open("w") as f:
        json.dump(obj, f, indent=1)
