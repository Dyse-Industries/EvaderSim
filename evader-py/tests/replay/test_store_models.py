"""The replay file keeps every model set its run recorded."""

from __future__ import annotations

from datetime import UTC, datetime
from pathlib import Path

import h5py

from evader_py.replay.store import RunMeta


def test_models_round_trip(tmp_path: Path) -> None:
    """RunMeta.models survives write/read; a file without models reads as empty."""
    models = {"/ugv/evader_estimator": [[1.0, {"rover": {"a": 1}}], [2.0, {"rover": {"a": 2}}]]}
    meta = RunMeta(name="r", recorded_at=datetime.now(UTC), time_source="sim", models=models)
    with h5py.File(tmp_path / "r.h5", "w") as f:
        meta.write(f.attrs)
        del f.attrs["models"]
        assert RunMeta.read(f.attrs).models == {}
        meta.write(f.attrs)
        assert RunMeta.read(f.attrs).models == models
