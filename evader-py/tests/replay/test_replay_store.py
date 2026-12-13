"""Isolated unit tests for evader_py.replay (synthetic timeseries in tmp_path)."""

import shutil
from datetime import UTC, datetime
from pathlib import Path

import numpy as np
import pytest

h5py = pytest.importorskip("h5py")

from evader_py.replay import ReplayStore, RunMeta, Scenario  # noqa: E402


def _synthetic_signals() -> dict[str, np.ndarray]:
    t_u = np.array([0.00, 0.05, 0.11, 0.16])
    u = np.column_stack([t_u, np.sin(t_u), np.cos(t_u)])

    t_pose = np.array([0.01, 0.03, 0.06, 0.09, 0.12, 0.15])
    pose = np.column_stack([t_pose, t_pose, 0.5 * t_pose, np.zeros_like(t_pose)])
    return {"u": u, "pose": pose}


def test_save_and_load_roundtrip(tmp_path: Path) -> None:
    """Roundtrip save and load preserves signals and metadata."""
    store = ReplayStore(tmp_path)
    signals = _synthetic_signals()
    ts = datetime(2026, 12, 11, 14, 30, 5, tzinfo=UTC)
    tags = Scenario(
        name="case_a",
        rover="rover",
        world="offroad",
        lighting="day",
        goals=({"name": "g1", "timestamp": 0.0, "content": {}},),
    )
    meta = RunMeta(name="synth", recorded_at=ts, time_source="sim", tags=tags)
    h5_path = store.save(signals, meta)

    assert h5_path == tmp_path / "2026-12-11" / "14-30-05.h5"
    loaded, loaded_meta = store.load(h5_path)
    assert loaded_meta == meta
    assert set(loaded.keys()) == {"u", "pose"}
    for k, arr in signals.items():
        np.testing.assert_allclose(loaded[k], arr)


def test_relative_symlinks_and_chronological_list_runs(tmp_path: Path) -> None:
    """Tag symlinks are relative and list_runs returns runs in chronological order."""
    store = ReplayStore(tmp_path)
    ts1 = datetime(2026, 12, 11, 14, 30, 5, tzinfo=UTC)
    ts2 = datetime(2026, 12, 11, 15, 2, 10, tzinfo=UTC)
    store.save(
        _synthetic_signals(),
        RunMeta(
            name="r1",
            recorded_at=ts1,
            time_source="sim",
            tags=Scenario(name="c1", rover="rover", world="offroad"),
        ),
    )
    store.save(
        _synthetic_signals(),
        RunMeta(
            name="r2",
            recorded_at=ts2,
            time_source="field",
            tags=Scenario(name="c2", rover="rover_heavy", world="offroad"),
        ),
    )

    offroad_runs = store.list_runs(tag="offroad")
    assert [p.name for p in offroad_runs] == [
        "2026-12-11-14-30-05.h5",
        "2026-12-11-15-02-10.h5",
    ]
    for link in offroad_runs:
        assert link.is_symlink()
        target = str(link.readlink())
        assert not Path(target).is_absolute()
        assert target.startswith("../2026-12-11/")

    assert [p.name for p in store.list_runs(tag="rover_heavy")] == ["2026-12-11-15-02-10.h5"]
    assert len(store.list_runs()) == 2


def test_reindex_rebuilds_deleted_tag_dir(tmp_path: Path) -> None:
    """Reindex rebuilds deleted tag symlinks from HDF5 attributes."""
    store = ReplayStore(tmp_path)
    ts = datetime(2026, 12, 11, 14, 30, 5, tzinfo=UTC)
    store.save(
        _synthetic_signals(),
        RunMeta(
            name="r1",
            recorded_at=ts,
            time_source="sim",
            tags=Scenario(name="c1", rover="rover", world="offroad"),
        ),
    )

    shutil.rmtree(tmp_path / "rover")
    assert store.list_runs(tag="rover") == []

    store.reindex()
    rebuilt = store.list_runs(tag="rover")
    assert [p.name for p in rebuilt] == ["2026-12-11-14-30-05.h5"]
