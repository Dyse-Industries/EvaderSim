"""ROS 2 bag extraction into HDF5 replay files.

A sim run with ``scenario.json`` is written to ``<store>/runs/<id>.h5``. A bag
with no scenario stays on the date path. Reading a bag imports rosbags.
"""

from __future__ import annotations

import json
import logging
import math
from collections.abc import Callable
from datetime import UTC, datetime
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

from evader_py.scenario import Scenario

if TYPE_CHECKING:
    from evader_py.replay.store import ReplayStore, RunMeta

log = logging.getLogger(__name__)


def _replay_types() -> tuple[type, type]:
    """Import the HDF5 store only when a bag is written."""
    from evader_py.replay.store import ReplayStore, RunMeta

    return ReplayStore, RunMeta


_Row = Callable[[object, float], list[float]]


def _stamp_s(msg: object, fallback_ns: int) -> float:
    header = getattr(msg, "header", None)
    stamp = getattr(header, "stamp", None)
    if stamp is not None and hasattr(stamp, "sec"):
        return float(stamp.sec) + float(getattr(stamp, "nanosec", 0)) * 1e-9
    return fallback_ns * 1e-9


def _yaw(q: object) -> float:
    w, x, y, z = float(q.w), float(q.x), float(q.y), float(q.z)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _odom(msg: object, t: float) -> list[float]:
    pos = msg.pose.pose.position
    vel = msg.twist.twist.linear
    return [
        t,
        float(pos.x),
        float(pos.y),
        float(pos.z),
        _yaw(msg.pose.pose.orientation),
        float(vel.x),
    ]


def _pose(msg: object, t: float) -> list[float]:
    pos = msg.pose.position
    return [t, float(pos.x), float(pos.y), float(pos.z), _yaw(msg.pose.orientation)]


def _twist(msg: object, t: float) -> list[float]:
    twist = getattr(msg, "twist", msg)
    lin, ang = twist.linear, twist.angular
    return [t, float(lin.x), float(lin.y), float(lin.z), float(ang.z)]


def _track(msg: object, t: float) -> list[float]:
    return [t, float(msg.state)]


def _drive(msg: object, t: float) -> list[float]:
    return [t, 1.0 if msg.active else 0.0, float(msg.steer), float(msg.throttle)]


_ROWS: dict[str, tuple[str, _Row]] = {
    "/ugv/odom": ("ugv_odom", _odom),
    "/uav/mavros/local_position/pose": ("uav_pose", _pose),
    "/uav/mavros/setpoint_velocity/cmd_vel": ("uav_cmd_vel", _twist),
    "/ugv/track_status": ("ugv_track", _track),
    "/ugv/drive_ff": ("ugv_drive", _drive),
}


def signal_row(topic: str, msg: object, t_ns: int) -> tuple[str, list[float]] | None:
    """One ``(name, [t, *values])`` row, or None when the topic is not stored."""
    spec = _ROWS.get(topic)
    if spec is None:
        return None
    name, build = spec
    return name, build(msg, _stamp_s(msg, t_ns))


def read_signals(bag: Path) -> dict[str, np.ndarray]:
    """Numeric timeseries from a closed bag. One dataset per stored topic."""
    from rosbags.highlevel import AnyReader

    rows: dict[str, list[list[float]]] = {}
    dropped: set[str] = set()
    with AnyReader([bag]) as reader:
        conns = [c for c in reader.connections if c.topic in _ROWS]
        for conn, t_ns, raw in reader.messages(connections=conns):
            try:
                msg = reader.deserialize(raw, conn.msgtype)
                parsed = signal_row(conn.topic, msg, t_ns)
            except (AttributeError, TypeError, ValueError) as exc:
                if conn.topic not in dropped:
                    dropped.add(conn.topic)
                    log.warning("dropping %s rows that do not deserialize: %s", conn.topic, exc)
                continue
            if parsed is None:
                continue
            name, values = parsed
            rows.setdefault(name, []).append(values)
    return {name: np.asarray(values, dtype=np.float64) for name, values in rows.items() if values}


class BagExtractor:
    """Extracts ROS 2 bags into a ReplayStore."""

    def __init__(self, store: ReplayStore | str | Path) -> None:
        """Initialize extractor with a ReplayStore or root path."""
        replay_store, _run_meta = _replay_types()
        self.store = store if isinstance(store, replay_store) else replay_store(store)

    @staticmethod
    def _recorded_at(bag: Path) -> datetime:
        from rosbags.highlevel import AnyReader

        with AnyReader([bag]) as reader:
            return datetime.fromtimestamp(reader.start_time * 1e-9, tz=UTC)

    @staticmethod
    def scenario_for(bag: Path) -> Scenario | None:
        """The scenario.json in the run directory that holds this bag, or None."""
        path = bag.parent / "scenario.json"
        if path.is_file():
            return Scenario.from_json(json.loads(path.read_text(encoding="utf-8")))
        return None

    def meta_from_bag(self, bag: Path, tags: Scenario | None) -> RunMeta:
        """Identity of one closed bag, with tags taken from its scenario.json when present."""
        run_meta = _replay_types()[1]
        if not (bag / "metadata.yaml").is_file():
            raise ValueError(f"not a closed bag: {bag}")
        recorded_at = self._recorded_at(bag)
        if tags is None:
            return run_meta(name=bag.name, recorded_at=recorded_at, time_source="field")
        return run_meta(
            name=tags.name or bag.name,
            recorded_at=recorded_at,
            time_source="sim",
            tags=tags,
        )

    def extract(self, bag_path: str | Path, *, force: bool = False) -> Path | None:
        """Extract a ROS 2 bag into the store and create tag symlinks.

        A sim bag is ``<store>/runs/<id>.h5``. A field bag stays on the date path.
        Returns None when that file already exists and ``force`` is false.
        """
        bag = Path(bag_path)
        tags = self.scenario_for(bag)
        meta = self.meta_from_bag(bag, tags)
        if tags is None:
            out_path = self.store.canonical_path(meta.recorded_at)
            if out_path.exists() and not force:
                return None
            return self.store.save(read_signals(bag), meta)
        out_path = replay_path(self.store.root, bag.parent.name)
        if out_path.exists() and not force:
            return None
        return self.store.write(out_path, read_signals(bag), meta)


def replay_path(store_root: Path, run_id: str) -> Path:
    """HDF5 path for one sim run. Existence of this file is the scan cache."""
    return Path(store_root) / "runs" / f"{run_id}.h5"


def _sim_meta(scenario: Scenario, run_id: str) -> RunMeta:
    run_meta = _replay_types()[1]
    return run_meta(
        name=scenario.name or run_id,
        recorded_at=datetime.now(UTC),
        time_source="sim",
        tags=scenario,
    )


def closed_bag(run_dir: Path) -> Path | None:
    """A closed rosbag2 directory that is a child of the run. Prefer the one named as the run."""
    if not run_dir.is_dir():
        return None
    preferred = run_dir / run_dir.name
    if (preferred / "metadata.yaml").is_file():
        return preferred
    for child in sorted(path for path in run_dir.iterdir() if path.is_dir()):
        if (child / "metadata.yaml").is_file():
            return child
    return None


def scan_runs(runs_dir: Path, store: ReplayStore) -> list[Path]:
    """Write ``<store>/runs/<id>.h5`` for each run that has a scenario and a closed bag.

    An existing file is left as it is. A run with no closed bag is left raw.
    """
    written: list[Path] = []
    if not runs_dir.is_dir():
        return written
    for run_dir in sorted(path for path in runs_dir.iterdir() if path.is_dir()):
        if not (run_dir / "scenario.json").is_file():
            continue
        out = replay_path(store.root, run_dir.name)
        if out.exists():
            continue
        bag = closed_bag(run_dir)
        if bag is None:
            continue
        try:
            scenario = Scenario.from_json(
                json.loads((run_dir / "scenario.json").read_text(encoding="utf-8"))
            )
            store.write(out, read_signals(bag), _sim_meta(scenario, run_dir.name))
        except Exception as exc:
            log.warning("scan %s: %s", run_dir.name, exc)
            continue
        written.append(out)
    return written
