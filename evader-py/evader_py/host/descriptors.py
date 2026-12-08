"""Pure-stdlib JSON descriptor I/O and directory enumeration (no model or NumPy imports)."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

COMPONENT_NAMES: tuple[str, ...] = (
    "car",
    "camera",
    "beacon",
    "detector",
    "estimator",
    "quad",
    "follow",
    "rc_mapping",
)
CONTROLLER_NAMES: tuple[str, ...] = ("follow", "rc_mapping")


def read_descriptor(path: Path) -> dict[str, Any]:
    """Read one ``models/<name>.json`` descriptor without instantiating models or adding defaults."""
    with path.open("r", encoding="utf-8") as handle:
        data = json.load(handle)
    if not isinstance(data, dict):
        raise ValueError(f"descriptor at {path} must be a JSON object")
    return data


def write_descriptor(desc: dict[str, Any], path: Path) -> None:
    """Write one ``models/<name>.json`` descriptor as standard RFC 8259 JSON."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        json.dump(desc, handle, indent=2, allow_nan=False)
        handle.write("\n")


def list_descriptors(models_dir: Path) -> dict[str, Path]:
    """Enumerate ``models/*.json`` files by file stem without reading or instantiating models."""
    if not models_dir.is_dir():
        return {}
    return {path.stem: path for path in sorted(models_dir.glob("*.json"))}


def read_descriptors_dir(models_dir: Path) -> dict[str, dict[str, Any]]:
    """Read all ``models/*.json`` descriptors in ``models_dir`` keyed by file stem."""
    return {stem: read_descriptor(path) for stem, path in list_descriptors(models_dir).items()}


def write_descriptors_dir(models_dir: Path, descriptors: dict[str, dict[str, Any]]) -> None:
    """Write ``models/<name>.json`` for each descriptor in ``descriptors``."""
    models_dir.mkdir(parents=True, exist_ok=True)
    for name, desc in descriptors.items():
        write_descriptor(desc, models_dir / f"{name}.json")
