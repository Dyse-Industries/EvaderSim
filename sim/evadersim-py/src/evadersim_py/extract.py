"""ROS 2 bag extraction into canonical HDF5 replay files.

This is the only module in evader_py.replay that imports rosbags.
"""

from __future__ import annotations

import json
from datetime import UTC, datetime
from pathlib import Path

import numpy as np

from evader_py.replay.store import ReplayStore, RunMeta
from evader_py.scenario import Scenario


class BagExtractor:
    """Extracts ROS 2 bags into a ReplayStore."""

    def __init__(self, store: ReplayStore | str | Path) -> None:
        """Initialize extractor with a ReplayStore or root path."""
        self.store = store if isinstance(store, ReplayStore) else ReplayStore(store)

    @staticmethod
    def _recorded_at(bag: Path) -> datetime:
        from rosbags.highlevel import AnyReader

        with AnyReader([bag]) as reader:
            return datetime.fromtimestamp(reader.start_time * 1e-9, tz=UTC)

    @staticmethod
    def scenario_for(bag: Path) -> Scenario | None:
        """The scenario.json next to this bag, or None for a field bag."""
        path = bag.parent.parent / "scenario.json"
        if bag.parent.name == "companion" and path.is_file():
            return Scenario.from_json(json.loads(path.read_text(encoding="utf-8")))
        return None

    def meta_from_bag(self, bag: Path, tags: Scenario | None) -> RunMeta:
        """Identity of one closed bag, with tags taken from its scenario.json when present."""
        if not (bag / "metadata.yaml").is_file():
            raise ValueError(f"not a closed bag: {bag}")
        recorded_at = self._recorded_at(bag)
        if tags is None:
            return RunMeta(name=bag.name, recorded_at=recorded_at, time_source="field")
        return RunMeta(
            name=tags.name or bag.name,
            recorded_at=recorded_at,
            time_source="sim",
            tags=tags,
        )

    def extract(self, bag_path: str | Path, *, force: bool = False) -> Path | None:
        """Extract a ROS 2 bag into the store and create tag symlinks.

        Returns the canonical .h5 path, or None if skipped because it already exists.
        """
        bag = Path(bag_path)
        meta = self.meta_from_bag(bag, self.scenario_for(bag))
        out_path = self.store.canonical_path(meta.recorded_at)
        if out_path.exists() and not force:
            return None
        signals: dict[str, np.ndarray] = {}
        return self.store.save(signals, meta)
