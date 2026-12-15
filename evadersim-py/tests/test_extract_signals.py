"""Row builders and the run-directory scan. No bag reader is required."""

import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from evader_py.scenario import Scenario
from evadersim_py.extract import signal_row


def _vec(x: float, y: float = 0.0, z: float = 0.0) -> SimpleNamespace:
    return SimpleNamespace(x=x, y=y, z=z)


def _quat() -> SimpleNamespace:
    return SimpleNamespace(w=1.0, x=0.0, y=0.0, z=0.0)


def test_odom_and_drive_rows() -> None:
    """Odom and drive commands become (t, *values) rows."""
    odom = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=3, nanosec=500_000_000)),
        pose=SimpleNamespace(
            pose=SimpleNamespace(position=_vec(1.0, 2.0, 0.0), orientation=_quat())
        ),
        twist=SimpleNamespace(twist=SimpleNamespace(linear=_vec(0.4))),
    )
    name, row = signal_row("/ugv/odom", odom, 0)
    assert name == "ugv_odom"
    assert row[0] == 3.5
    assert row[1:4] == [1.0, 2.0, 0.0]
    assert row[4] == 0.0
    assert row[5] == 0.4

    drive = SimpleNamespace(active=True, steer=-0.2, throttle=0.5)
    name, row = signal_row("/ugv/drive_ff", drive, 2_000_000_000)
    assert name == "ugv_drive"
    assert row == [2.0, 1.0, -0.2, 0.5]

    stamped = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=4, nanosec=0)),
        active=True,
        steer=0.1,
        throttle=0.2,
    )
    name, row = signal_row("/ugv/drive_ff", stamped, 9_000_000_000)
    assert row[0] == 4.0

    setpoint = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=5, nanosec=250_000_000)),
        velocity=_vec(0.5, -1.5, 0.0),
        yaw_rate=-0.05,
    )
    name, row = signal_row("/uav/mavros/setpoint_raw/local", setpoint, 0)
    assert name == "uav_cmd_vel"
    assert row == [5.25, 0.5, -1.5, 0.0, -0.05]


def test_unknown_topic_is_skipped() -> None:
    """Topics outside the stored set produce no row."""
    assert signal_row("/uav/bore_ir/image", SimpleNamespace(), 0) is None


def test_scan_writes_h5_once(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """A closed bag is written once. A run with no bag, or a bag under companion/, is not."""
    import evadersim_py.extract as extract

    runs = tmp_path / "runs"
    run_id = "abc123"
    bag = runs / run_id / run_id
    bag.mkdir(parents=True)
    (bag / "metadata.yaml").write_text("rosbag2_bagfile_information:\n", encoding="utf-8")
    scenario = Scenario(name="track", rover="evadersim_rover", world="air_ground", lighting="cave")
    payload = json.dumps(scenario.to_json())
    (runs / run_id / "scenario.json").write_text(payload, encoding="utf-8")

    bare = runs / "bare"
    bare.mkdir()
    (bare / "scenario.json").write_text(payload, encoding="utf-8")

    nested = runs / "old" / "companion" / "old"
    nested.mkdir(parents=True)
    (nested / "metadata.yaml").write_text("rosbag2_bagfile_information:\n", encoding="utf-8")
    (runs / "old" / "scenario.json").write_text(payload, encoding="utf-8")

    calls: list[Path] = []

    def _read(bag_path: Path) -> dict[str, list[list[float]]]:
        calls.append(bag_path)
        return {"ugv_odom": [[0.0, 1.0]]}

    def _meta(sc: Scenario, rid: str) -> SimpleNamespace:
        return SimpleNamespace(tags=sc, name=sc.name, run_id=rid)

    class _Store:
        def __init__(self, root: Path) -> None:
            self.root = root
            self.writes: list[tuple[Path, tuple[str, ...]]] = []

        def write(
            self, path: Path, signals: dict[str, list[list[float]]], meta: SimpleNamespace
        ) -> Path:
            self.writes.append((path, meta.tags.labels()))
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(b"h5")
            return path

    monkeypatch.setattr(extract, "read_signals", _read)
    monkeypatch.setattr(extract, "_sim_meta", _meta)
    store = _Store(tmp_path / "replay")
    written = extract.scan_runs(runs, store, False)
    assert written == [store.root / "runs" / f"{run_id}.h5"]
    assert store.writes == [(written[0], ("track", "evadersim_rover", "air_ground", "cave"))]
    assert calls == [bag]
    assert not any(path.is_symlink() for path in (runs / run_id).rglob("*"))

    assert extract.scan_runs(runs, store, False) == []
    assert calls == [bag]
    assert len(store.writes) == 1
