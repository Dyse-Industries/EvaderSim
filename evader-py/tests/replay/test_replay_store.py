"""Isolated unit tests for evader_py.replay (synthetic timeseries in tmp_path)."""

import shutil
from datetime import UTC, datetime
from pathlib import Path

import numpy as np

from evader_py.replay import ReplayStore, RunMeta, Scenario


def _synthetic_signals() -> dict[str, np.ndarray]:
    t_u = np.array([0.00, 0.05, 0.11, 0.16])
    u = np.column_stack([t_u, np.sin(t_u), np.cos(t_u)])

    t_pose = np.array([0.01, 0.03, 0.06, 0.09, 0.12, 0.15])
    pose = np.column_stack([t_pose, t_pose, 0.5 * t_pose, np.zeros_like(t_pose)])
    return {"u": u, "pose": pose}


def _write(store: ReplayStore, run_id: str, meta: RunMeta) -> Path:
    return store.write(store.root / "runs" / f"{run_id}.h5", _synthetic_signals(), meta)


def test_write_and_load_roundtrip(tmp_path: Path) -> None:
    """Roundtrip write and load preserves signals and metadata."""
    store = ReplayStore(tmp_path)
    signals = _synthetic_signals()
    ts = datetime(2026, 12, 11, 14, 30, 5, tzinfo=UTC)
    tags = Scenario(
        name="case_a",
        rover="rover",
        terrain="offroad",
        lighting="day",
        goals=({"name": "g1", "timestamp": 0.0, "content": {}},),
    )
    meta = RunMeta(name="synth", recorded_at=ts, time_source="sim", tags=tags)
    h5_path = store.write(store.root / "runs" / "case_a.h5", signals, meta)

    assert h5_path == tmp_path / "runs" / "case_a.h5"
    loaded, loaded_meta = store.load(h5_path)
    assert loaded_meta == meta
    assert set(loaded.keys()) == {"u", "pose"}
    for k, arr in signals.items():
        np.testing.assert_allclose(loaded[k], arr)


def test_relative_symlinks_and_list_runs(tmp_path: Path) -> None:
    """Tag symlinks are relative and list_runs returns runs/*.h5."""
    store = ReplayStore(tmp_path)
    ts1 = datetime(2026, 12, 11, 14, 30, 5, tzinfo=UTC)
    ts2 = datetime(2026, 12, 11, 15, 2, 10, tzinfo=UTC)
    _write(
        store,
        "r1",
        RunMeta(
            name="r1",
            recorded_at=ts1,
            time_source="sim",
            tags=Scenario(name="c1", rover="rover", terrain="offroad"),
        ),
    )
    _write(
        store,
        "r2",
        RunMeta(
            name="r2",
            recorded_at=ts2,
            time_source="field",
            tags=Scenario(name="c2", rover="rover_heavy", terrain="offroad"),
        ),
    )

    offroad_links = sorted((tmp_path / "offroad").glob("*.h5"))
    assert [p.name for p in offroad_links] == ["runs-r1.h5", "runs-r2.h5"]
    for link in offroad_links:
        assert link.is_symlink()
        target = str(link.readlink())
        assert not Path(target).is_absolute()
        assert target.startswith("../runs/")

    offroad_runs = store.list_runs(tag="offroad")
    assert offroad_runs == [
        (tmp_path / "runs" / "r1.h5").resolve(),
        (tmp_path / "runs" / "r2.h5").resolve(),
    ]
    assert all(not p.is_symlink() for p in offroad_runs)

    assert [p.name for p in store.list_runs(tag="rover_heavy")] == ["r2.h5"]
    assert store.list_runs(tags=["rover", "rover_heavy"]) == []
    assert [p.name for p in store.list_runs(tags=["offroad", "rover_heavy"])] == ["r2.h5"]
    assert [p.name for p in store.list_runs()] == ["r1.h5", "r2.h5"]


def test_reindex_rebuilds_deleted_tag_dir(tmp_path: Path) -> None:
    """Reindex rebuilds deleted tag symlinks from runs/*.h5."""
    store = ReplayStore(tmp_path)
    ts = datetime(2026, 12, 11, 14, 30, 5, tzinfo=UTC)
    _write(
        store,
        "r1",
        RunMeta(
            name="r1",
            recorded_at=ts,
            time_source="sim",
            tags=Scenario(name="c1", rover="rover", terrain="offroad"),
        ),
    )

    shutil.rmtree(tmp_path / "rover")
    assert store.list_runs(tag="rover") == []

    store.reindex()
    rebuilt = store.list_runs(tag="rover")
    assert rebuilt == [(tmp_path / "runs" / "r1.h5").resolve()]
    assert str((tmp_path / "rover" / "runs-r1.h5").readlink()) == "../runs/r1.h5"
