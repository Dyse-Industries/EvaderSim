"""ROS 2 bag extraction into HDF5 replay files.

A sim run with ``scenario.json`` is written to ``<store>/runs/<id>.h5``. Every message on a
node's ``~/models`` topic goes into the file's ``models`` attribute, stamped, in order.
Reading a bag imports rosbags.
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

from evader_py.replay.store import FLIGHT_MODES, FLIGHT_PHASES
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


def _rpy(q: object) -> tuple[float, float, float]:
    w, x, y, z = float(q.w), float(q.x), float(q.y), float(q.z)
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def _yaw(q: object) -> float:
    return _rpy(q)[2]


def _planar_yaw_cov(pose_with_cov: object) -> list[float]:
    cov = getattr(pose_with_cov, "covariance", None)
    if cov is None or len(cov) < 36:
        return [0.0, 0.0, 0.0, 0.0]
    cxx, cxy, cyy, cyaw = float(cov[0]), float(cov[1]), float(cov[7]), float(cov[35])
    if cxx < 0.0:
        cxx, cxy = 0.0, 0.0
    if cyy < 0.0:
        cyy, cxy = 0.0, 0.0
    if cyaw < 0.0:
        cyaw = 0.0
    return [cxx, cxy, cyy, cyaw]


def _odom(msg: object, t: float) -> list[float]:
    pos = msg.pose.pose.position  # type: ignore[attr-defined]
    vel = msg.twist.twist.linear  # type: ignore[attr-defined]
    return [
        t,
        float(pos.x),
        float(pos.y),
        float(pos.z),
        _yaw(msg.pose.pose.orientation),  # type: ignore[attr-defined]
        float(vel.x),
        *_planar_yaw_cov(msg.pose),  # type: ignore[attr-defined]
    ]


def _pose(msg: object, t: float) -> list[float]:
    pos = msg.pose.position  # type: ignore[attr-defined]
    roll, pitch, yaw = _rpy(msg.pose.orientation)  # type: ignore[attr-defined]
    return [t, float(pos.x), float(pos.y), float(pos.z), yaw, roll, pitch]


def _position_target(msg: object, t: float) -> list[float]:
    vel = msg.velocity  # type: ignore[attr-defined]
    return [t, float(vel.x), float(vel.y), float(vel.z), float(msg.yaw_rate)]  # type: ignore[attr-defined]


def _track(msg: object, t: float) -> list[float]:
    return [t, float(msg.state)]  # type: ignore[attr-defined]


def _drive(msg: object, t: float) -> list[float]:
    return [
        t,
        1.0 if msg.active else 0.0,  # type: ignore[attr-defined]
        float(msg.steer),  # type: ignore[attr-defined]
        float(msg.throttle),  # type: ignore[attr-defined]
    ]


def _flight_phase(msg: object, t: float) -> list[float]:
    mode = str(getattr(msg, "mode", "") or "").strip().lower()
    phase = str(getattr(msg, "phase", "") or mode).strip().upper()
    mode_id = float(FLIGHT_MODES.index(mode)) if mode in FLIGHT_MODES else -1.0
    phase_id = float(FLIGHT_PHASES.index(phase)) if phase in FLIGHT_PHASES else -1.0
    return [t, mode_id, phase_id]


def _beacon_obs(msg: object, t: float) -> list[float]:
    valid = bool(getattr(msg, "pose_valid", False))
    p = msg.pose.pose.position  # type: ignore[attr-defined]
    q = msg.pose.pose.orientation  # type: ignore[attr-defined]
    return [
        t,
        1.0 if valid else 0.0,
        float(p.x) if valid else 0.0,
        float(p.y) if valid else 0.0,
        float(p.z) if valid else 0.0,
        float(q.x) if valid else 0.0,
        float(q.y) if valid else 0.0,
        float(q.z) if valid else 0.0,
        float(q.w) if valid else 1.0,
        float(getattr(msg, "n_blobs", 0)),
        float(getattr(msg, "reprojection_rms_px", 0.0)),
    ]


_STEER_JOINTS = ("front_left_steering_joint", "front_right_steering_joint")
_WHEEL_JOINTS = (
    "front_left_wheel_joint",
    "front_right_wheel_joint",
    "rear_left_wheel_joint",
    "rear_right_wheel_joint",
)


def _rc_channels(msg: object, t: float) -> list[float]:
    ch = list(getattr(msg, "channels", ()))
    return [t, *(float(ch[i]) if i < len(ch) else 0.0 for i in range(4))]


def _joint_states(msg: object, t: float) -> list[float]:
    names = list(getattr(msg, "name", ()))
    pos = list(getattr(msg, "position", ()))
    vel = list(getattr(msg, "velocity", ()))
    pos_by_name = {n: float(pos[i]) for i, n in enumerate(names) if i < len(pos)}
    vel_by_name = {n: float(vel[i]) for i, n in enumerate(names) if i < len(vel)}
    steer = [pos_by_name.get(j, math.nan) for j in _STEER_JOINTS]
    wheels = [vel_by_name.get(j, math.nan) for j in _WHEEL_JOINTS]
    return [t, *steer, *wheels]


_ROWS: dict[str, tuple[str, _Row]] = {
    "/ugv/odom": ("ugv_odom", _odom),
    "/uav/mavros/local_position/pose": ("uav_pose", _pose),
    "/uav/mavros/setpoint_raw/local": ("uav_cmd_vel", _position_target),
    "/ugv/mavros/setpoint_raw/local": ("ugv_cmd_vel", _position_target),
    "/ugv/mavros/rc/in": ("ugv_rc_in", _rc_channels),
    "/ugv/mavros/rc/out": ("ugv_rc_out", _rc_channels),
    "/ugv/joint_states": ("ugv_joint_states", _joint_states),
    "/ugv/track_status": ("ugv_track", _track),
    "/ugv/drive_ff": ("ugv_drive", _drive),
    "/uav/flight_phase": ("uav_flight_phase", _flight_phase),
    "/uav/beacon/observation": ("beacon_obs", _beacon_obs),
}


def signal_row(topic: str, msg: object, t_ns: int) -> tuple[str, list[float]] | None:
    """One ``(name, [t, *values])`` row, or None when the topic is not stored."""
    spec = _ROWS.get(topic)
    if spec is None:
        return None
    name, build = spec
    return name, build(msg, _stamp_s(msg, t_ns))


def read_signals(bag: Path, ir_stride: int = 15) -> dict[str, np.ndarray]:
    """Numeric timeseries and sampled bore IR images from a closed bag."""
    from rosbags.highlevel import AnyReader

    rows: dict[str, list[list[float]]] = {}
    dropped: set[str] = set()
    ir_cam_info: np.ndarray | None = None
    ir_times: list[float] = []
    ir_images: list[np.ndarray] = []
    ir_idx = 0
    wanted = set(_ROWS) | {"/uav/bore_ir/camera_info", "/uav/bore_ir/image_raw"}
    with AnyReader([bag]) as reader:
        conns = [c for c in reader.connections if c.topic in wanted]
        for conn, t_ns, raw in reader.messages(connections=conns):
            try:
                if conn.topic == "/uav/bore_ir/camera_info":
                    if ir_cam_info is None:
                        msg = reader.deserialize(raw, conn.msgtype)
                        ir_cam_info = np.array(
                            [
                                float(msg.width),
                                float(msg.height),
                                float(msg.k[0]),
                                float(msg.k[4]),
                                float(msg.k[2]),
                                float(msg.k[5]),
                            ],
                            dtype=np.float64,
                        )
                    continue
                if conn.topic == "/uav/bore_ir/image_raw":
                    if ir_idx % max(1, ir_stride) == 0:
                        msg = reader.deserialize(raw, conn.msgtype)
                        ir_times.append(_stamp_s(msg, t_ns))
                        ir_images.append(
                            np.frombuffer(msg.data, dtype=np.uint8)
                            .reshape(int(msg.height), int(msg.width))
                            .copy()
                        )
                    ir_idx += 1
                    continue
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
    out = {name: np.asarray(values, dtype=np.float64) for name, values in rows.items() if values}
    if ir_cam_info is not None:
        out["bore_ir_camera_info"] = ir_cam_info
    if ir_times and ir_images:
        out["bore_ir_times"] = np.asarray(ir_times, dtype=np.float64)
        out["bore_ir_images"] = np.stack(ir_images, axis=0)
    return out


def read_models(bag: Path) -> dict[str, list[list[object]]]:
    """``{node: [[stamp_s, {model: params}], ...]}``: every ``~/models`` message, in order."""
    from rosbags.highlevel import AnyReader

    out: dict[str, list[list[object]]] = {}
    with AnyReader([bag]) as reader:
        conns = [
            c
            for c in reader.connections
            if c.topic.endswith("/models") and c.msgtype == "std_msgs/msg/String"
        ]
        for conn, t_ns, raw in reader.messages(connections=conns):
            models = json.loads(reader.deserialize(raw, conn.msgtype).data)
            out.setdefault(conn.topic.removesuffix("/models"), []).append([t_ns * 1e-9, models])
    return out


def replay_path(store_root: Path, run_id: str) -> Path:
    """HDF5 path for one sim run. Existence of this file is the scan cache."""
    return Path(store_root) / "runs" / f"{run_id}.h5"


def _sim_meta(scenario: Scenario, run_id: str, models: dict | None = None) -> RunMeta:
    run_meta = _replay_types()[1]
    return run_meta(
        name=scenario.name or run_id,
        recorded_at=datetime.now(UTC),
        time_source="sim",
        tags=scenario,
        models=models or {},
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


def scan_runs(runs_dir: Path, store: ReplayStore, force: bool) -> list[Path]:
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
        if out.exists() and not force:
            continue
        bag = closed_bag(run_dir)
        if bag is None:
            continue
        try:
            scenario = Scenario.from_json(
                json.loads((run_dir / "scenario.json").read_text(encoding="utf-8"))
            )
            meta = _sim_meta(scenario, run_dir.name, read_models(bag))
            store.write(out, read_signals(bag), meta)
        except Exception as exc:
            log.warning("scan %s: %s", run_dir.name, exc)
            continue
        written.append(out)
    return written
