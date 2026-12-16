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


def test_odom_cov_pose_rpy_phase_and_beacon_rows() -> None:
    """Covariance, UAV RPY, flight phase, and beacon observations serialize cleanly."""
    cov = [-1.0] * 36
    cov[0], cov[1], cov[7], cov[35] = 0.04, 0.01, 0.09, -1.0
    odom = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0)),
        pose=SimpleNamespace(
            pose=SimpleNamespace(position=_vec(2.0, 3.0, 0.0), orientation=_quat()),
            covariance=cov,
        ),
        twist=SimpleNamespace(twist=SimpleNamespace(linear=_vec(1.2))),
    )
    name, row = signal_row("/ugv/odom", odom, 0)  # type: ignore[misc]
    assert name == "ugv_odom"
    assert row[6:10] == [0.04, 0.01, 0.09, 0.0]

    uav_pose = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=2, nanosec=0)),
        pose=SimpleNamespace(position=_vec(0.0, 0.0, 8.0), orientation=_quat()),
    )
    name, row = signal_row("/uav/mavros/local_position/pose", uav_pose, 0)  # type: ignore[misc]
    assert name == "uav_pose"
    assert row == [2.0, 0.0, 0.0, 8.0, 0.0, 0.0, 0.0]

    phase = SimpleNamespace(mode="follow", phase="FOLLOW")
    name, row = signal_row("/uav/flight_phase", phase, 4_500_000_000)  # type: ignore[misc]
    assert name == "uav_flight_phase"
    assert row[0] == 4.5
    assert row[1] == 3.0
    assert row[2] >= 0.0

    obs = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=6, nanosec=0)),
        pose_valid=True,
        pose=SimpleNamespace(
            pose=SimpleNamespace(position=_vec(0.1, -0.2, 7.5), orientation=_quat())
        ),
        n_blobs=4,
        reprojection_rms_px=0.75,
    )
    name, row = signal_row("/uav/beacon/observation", obs, 0)  # type: ignore[misc]
    assert name == "beacon_obs"
    assert row == [6.0, 1.0, 0.1, -0.2, 7.5, 0.0, 0.0, 0.0, 1.0, 4.0, 0.75]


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

    def _meta(sc: Scenario, rid: str, models: dict) -> SimpleNamespace:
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
    monkeypatch.setattr(extract, "read_models", lambda _bag: {})
    store = _Store(tmp_path / "replay")
    written = extract.scan_runs(runs, store, False)
    assert written == [store.root / "runs" / f"{run_id}.h5"]
    assert store.writes == [(written[0], ("track", "evadersim_rover", "air_ground", "cave"))]
    assert calls == [bag]
    assert not any(path.is_symlink() for path in (runs / run_id).rglob("*"))

    assert extract.scan_runs(runs, store, False) == []
    assert calls == [bag]
    assert len(store.writes) == 1


def test_read_models_keeps_every_set(tmp_path: Path) -> None:
    """Each ~/models message is kept, stamped and in order, per node; other topics are not read."""
    from rosbags.rosbag2 import Writer
    from rosbags.typesys import Stores, get_typestore

    from evadersim_py.extract import read_models

    store = get_typestore(Stores.ROS2_JAZZY)
    string = store.types["std_msgs/msg/String"]
    bag = tmp_path / "bag"
    sets = [
        ("/ugv/ugv_estimator/models", 1_000_000_000, {"rover": {"beacon_height_m": 0.13}}),
        ("/uav/beacon_detector/models", 1_500_000_000, {"beacon": {"led_radius_m": 0.035}}),
        ("/ugv/ugv_estimator/models", 2_000_000_000, {"rover": {"beacon_height_m": 0.14}}),
        ("/ugv/ugv_estimator/status", 2_500_000_000, {"not": "models"}),
    ]
    with Writer(bag, version=8) as writer:
        conns = {
            topic: writer.add_connection(topic, "std_msgs/msg/String", typestore=store)
            for topic in dict.fromkeys(t for t, _, _ in sets)
        }
        for topic, t_ns, models in sets:
            raw = store.serialize_cdr(string(data=json.dumps(models)), "std_msgs/msg/String")
            writer.write(conns[topic], t_ns, raw)

    assert read_models(bag) == {
        "/ugv/ugv_estimator": [
            [1.0, {"rover": {"beacon_height_m": 0.13}}],
            [2.0, {"rover": {"beacon_height_m": 0.14}}],
        ],
        "/uav/beacon_detector": [[1.5, {"beacon": {"led_radius_m": 0.035}}]],
    }
