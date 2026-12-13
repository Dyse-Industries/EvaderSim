"""HDF5 storage, relative symlink management, and run discovery."""

from __future__ import annotations

import os
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

import h5py
import numpy as np

from evader_py.scenario import Scenario

SCHEMA_VERSION = 3


@dataclass(frozen=True)
class RunMeta:
    """Root attributes of one canonical replay file."""

    name: str
    recorded_at: datetime
    time_source: str
    tags: Scenario = field(default_factory=Scenario)
    schema_version: int = SCHEMA_VERSION

    def write(self, attrs: h5py.AttributeManager) -> None:
        """Write root attributes to an HDF5 file."""
        attrs["schema_version"] = self.schema_version
        attrs["name"] = self.name
        attrs["recorded_at"] = self.recorded_at.isoformat()
        attrs["time_source"] = self.time_source
        attrs["tags"] = self.tags.to_h5_attr()

    @classmethod
    def read(cls, attrs: h5py.AttributeManager) -> RunMeta:
        """Read root attributes from an HDF5 file."""
        return cls(
            name=str(attrs["name"]),
            recorded_at=datetime.fromisoformat(str(attrs["recorded_at"])),
            time_source=str(attrs["time_source"]),
            tags=Scenario.from_h5_attr(str(attrs.get("tags", ""))),
            schema_version=int(attrs["schema_version"]),
        )


class ReplayStore:
    """Manages canonical HDF5 files and relative tag symlinks under a replay root."""

    def __init__(self, root: str | Path) -> None:
        """Initialize a replay store with a root directory."""
        self.root = Path(root)

    def canonical_path(self, recorded_at: datetime) -> Path:
        """Return canonical path: root/YYYY-MM-DD/HH-MM-SS.h5."""
        return (
            self.root / recorded_at.strftime("%Y-%m-%d") / f"{recorded_at.strftime('%H-%M-%S')}.h5"
        )

    def link_run(self, h5_path: Path, tags: Scenario) -> list[Path]:
        """Create relative symlinks: <tag>/YYYY-MM-DD-HH-MM-SS.h5 -> ../YYYY-MM-DD/HH-MM-SS.h5."""
        date_dir = h5_path.parent.name
        flat_name = f"{date_dir}-{h5_path.name}"
        links: list[Path] = []
        for tag in tags.labels():
            link_path = self.root / tag / flat_name
            link_path.parent.mkdir(parents=True, exist_ok=True)
            rel_target = os.path.relpath(h5_path, start=link_path.parent)
            if link_path.is_symlink() or link_path.exists():
                link_path.unlink()
            link_path.symlink_to(rel_target)
            links.append(link_path)
        return links

    def write(self, path: Path, signals: dict[str, np.ndarray], meta: RunMeta) -> Path:
        """Write one replay file at ``path`` and create tag symlinks."""
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        with h5py.File(path, "w") as f:
            meta.write(f.attrs)
            for sig_name, arr in signals.items():
                f.create_dataset(
                    sig_name, data=np.asarray(arr, dtype=np.float64), compression="gzip"
                )
        self.link_run(path, meta.tags)
        return path

    def save(self, signals: dict[str, np.ndarray], meta: RunMeta) -> Path:
        """Write unaligned (t, *values) timeseries arrays to canonical HDF5 and create tag symlinks."""
        return self.write(self.canonical_path(meta.recorded_at), signals, meta)

    @staticmethod
    def load(h5_path: str | Path) -> tuple[dict[str, np.ndarray], RunMeta]:
        """Load timeseries arrays and root metadata from an HDF5 replay file."""
        with h5py.File(h5_path, "r") as f:
            signals = {k: f[k][:] for k in f}
            return signals, RunMeta.read(f.attrs)

    def list_runs(self, tag: str | None = None) -> list[Path]:
        """Return chronologically sorted .h5 paths for a tag (or all canonical runs)."""
        if tag:
            tag_dir = self.root / tag
            return sorted(tag_dir.glob("*.h5")) if tag_dir.exists() else []
        return sorted(p for p in self.root.glob("????-??-??/*.h5") if not p.is_symlink())

    def reindex(self) -> list[Path]:
        """Scan canonical YYYY-MM-DD/*.h5 files and rebuild all relative tag symlinks."""
        created: list[Path] = []
        for h5_path in self.list_runs():
            with h5py.File(h5_path, "r") as f:
                tags = Scenario.from_h5_attr(str(f.attrs.get("tags", "")))
            created.extend(self.link_run(h5_path, tags))
        return created
