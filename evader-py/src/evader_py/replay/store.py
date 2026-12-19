"""HDF5 storage, relative symlink management, and run discovery."""

from __future__ import annotations

import json
import os
from collections.abc import Sequence
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

import h5py
import numpy as np

from evader_py.scenario import Scenario

SCHEMA_VERSION = 3
TRACK_LABELS: tuple[str, ...] = ("ACQ", "LOCK", "COAST", "LOST")
FLIGHT_MODES: tuple[str, ...] = ("idle", "pose", "velocity", "follow")
FLIGHT_PHASES: tuple[str, ...] = (
    "IDLE",
    "CONNECT",
    "ARM",
    "TAKEOFF",
    "GOTO",
    "HOLD",
    "FOLLOW",
    "CORNER_ESCAPE",
    "LAND",
)


@dataclass(frozen=True)
class RunMeta:
    """Root attributes of one canonical replay file."""

    name: str
    recorded_at: datetime
    time_source: str
    tags: Scenario = field(default_factory=Scenario)
    schema_version: int = SCHEMA_VERSION
    # {node: [[stamp_s, {model: params}], ...]}: every model set each node ran with, in order.
    models: dict[str, list] = field(default_factory=dict)

    def write(self, attrs: h5py.AttributeManager) -> None:
        """Write root attributes to an HDF5 file."""
        attrs["schema_version"] = self.schema_version
        attrs["name"] = self.name
        attrs["recorded_at"] = self.recorded_at.isoformat()
        attrs["time_source"] = self.time_source
        attrs["tags"] = self.tags.to_h5_attr()
        attrs["models"] = json.dumps(self.models)

    @classmethod
    def read(cls, attrs: h5py.AttributeManager) -> RunMeta:
        """Read root attributes from an HDF5 file."""
        return cls(
            name=str(attrs["name"]),
            recorded_at=datetime.fromisoformat(str(attrs["recorded_at"])),
            time_source=str(attrs["time_source"]),
            tags=Scenario.from_h5_attr(str(attrs.get("tags", ""))),
            schema_version=int(attrs["schema_version"]),
            models=json.loads(str(attrs.get("models", "{}"))),
        )


class ReplayStore:
    """Manages canonical HDF5 files and relative tag symlinks under a replay root."""

    def __init__(self, root: str | Path) -> None:
        """Initialize a replay store with a root directory."""
        self.root = Path(root)

    def link_run(self, h5_path: Path, tags: Scenario) -> list[Path]:
        """Create relative symlinks: ``<tag>/runs-<id>.h5`` -> ``../runs/<id>.h5``."""
        parent = h5_path.parent.name
        flat_name = f"{parent}-{h5_path.name}"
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
                data = np.asarray(arr)
                if data.dtype != np.uint8:
                    data = data.astype(np.float64)
                f.create_dataset(sig_name, data=data, compression="gzip")
        self.link_run(path, meta.tags)
        return path

    @staticmethod
    def load(h5_path: str | Path) -> tuple[dict[str, np.ndarray], RunMeta]:
        """Load timeseries arrays and root metadata from an HDF5 replay file."""
        with h5py.File(h5_path, "r") as f:
            signals = {k: f[k][:] for k in f}
            return signals, RunMeta.read(f.attrs)

    def list_runs(
        self,
        tag: str | Sequence[str] | None = None,
        *,
        tags: str | Sequence[str] | None = None,
    ) -> list[Path]:
        """Return sorted real ``.h5`` paths, or the intersection across ``tag``/``tags`` when set."""
        selected = tags if tags is not None else tag
        if selected is not None:
            tag_list = [selected] if isinstance(selected, str) else list(selected)
            if not tag_list:
                return []
            runs: set[Path] | None = None
            for name in tag_list:
                tag_dir = self.root / name
                if not tag_dir.is_dir():
                    return []
                tag_runs = {file.resolve() for file in tag_dir.glob("*.h5") if file.exists()}
                runs = tag_runs if runs is None else runs & tag_runs
                if not runs:
                    return []
            return sorted(runs or ())
        return sorted(p.resolve() for p in self.root.glob("runs/*.h5") if not p.is_symlink())

    def reindex(self) -> list[Path]:
        """Scan ``runs/*.h5`` and rebuild relative tag symlinks."""
        created: list[Path] = []
        for h5_path in self.list_runs():
            with h5py.File(h5_path, "r") as f:
                tags = Scenario.from_h5_attr(str(f.attrs.get("tags", "")))
            created.extend(self.link_run(h5_path, tags))
        return created
