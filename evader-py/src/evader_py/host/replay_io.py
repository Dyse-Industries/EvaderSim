"""Shared helpers for reading P1 replay folders across pool / simulate / grade."""

from __future__ import annotations

import json
from collections import defaultdict
from pathlib import Path
from typing import Any


def read_jsonl(path: Path) -> list[dict[str, Any]]:
    """Load newline-delimited JSON objects from ``path``."""
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def replay_id(replay_dir: Path) -> str:
    """Stable run id from ``manifest.json``, legacy ``source.json``, or the directory name."""
    manifest_path = replay_dir / "manifest.json"
    if manifest_path.is_file():
        rid = json.loads(manifest_path.read_text()).get("run_id")
        if rid:
            return str(rid)
    source_path = replay_dir / "source.json"
    if source_path.is_file():
        stamp = json.loads(source_path.read_text()).get("stamp")
        if stamp:
            return str(stamp)
    return replay_dir.name


def cohort_id_of(replay_dir: Path) -> str:
    """Return ``cohort_id`` from the run manifest.

    Raises ``ValueError`` when the manifest is missing or has no ``cohort_id``.
    """
    manifest_path = replay_dir / "manifest.json"
    if not manifest_path.is_file():
        raise ValueError(f"missing manifest.json in {replay_dir}")
    key = json.loads(manifest_path.read_text()).get("cohort_id")
    if not key:
        raise ValueError(f"manifest.json in {replay_dir} has no cohort_id")
    return str(key)


def group_by_cohort(replay_dirs: list[Path]) -> dict[str, list[Path]]:
    """Group replay directories by ``cohort_id``, sorted by key."""
    grouped: dict[str, list[Path]] = defaultdict(list)
    for rdir in replay_dirs:
        grouped[cohort_id_of(rdir)].append(rdir)
    return dict(sorted(grouped.items()))


def is_valid_replay(replay_dir: Path) -> bool:
    """True when ``replay_dir`` has the structured P1 contract and is not quarantined."""
    if not replay_dir.is_dir():
        return False
    if (replay_dir / "quarantine.json").is_file():
        return False
    return (
        (replay_dir / "manifest.json").is_file()
        and (replay_dir / "series" / "estimates.jsonl").is_file()
        and (replay_dir / "series" / "truth.jsonl").is_file()
    )


def list_valid_replays(runs_root: Path) -> list[Path]:
    """Sorted valid P1 replay folders under ``runs_root`` (usually ``analysis/runs``)."""
    if not runs_root.is_dir():
        return []
    return sorted(path for path in runs_root.iterdir() if is_valid_replay(path))
