#!/usr/bin/env python
"""Read a companion bag or a frames extract into the streams an analysis run uses.

An ``.mcap`` needs ``mcap`` and ``mcap-ros2-support``. A ``.jsonl`` extract is the
same streams, one object per line. Parameters are ``/parameter_events`` in a bag,
or ``kind: param`` lines in an extract. Truth is a ``/truth`` topic whose text is
one harness row, or ``kind: truth`` lines. A ``kind: meta`` line is ignored. This module does not
join truth to an algorithm.
"""

from __future__ import annotations

import json
import math
import struct
from collections.abc import Iterator
from pathlib import Path
from typing import Any

from evader_py.host.truth_keys import is_truth_row, normalize_truth_row

CONSISTENCY_TOPICS = (
    "/uav/bore_ir/camera_info",
    "/tf_static",
    "/tf",
    "/ugv/mavros/rc/in",
    "/uav/beacon/observation",
    "/ugv/odom",
    "/uav/mavros/setpoint_velocity/cmd_vel",
)
TRACKING_TOPICS = ("/ugv/odom", "/tf")
TRACK_STATUS_TOPIC = "/ugv/track_status"
RUN_STATS_TOPIC = "/companion/run_stats"
# Latched JSON records of the car configuration each node resolved (evader_py.estimation.rover_config).
ESTIMATOR_CONFIG_TOPIC = "/ugv/ugv_estimator/resolved_config"
DETECTOR_CONFIG_TOPIC = "/uav/beacon_detector/resolved_config"
RESOLVED_CONFIG_TOPICS = (ESTIMATOR_CONFIG_TOPIC, DETECTOR_CONFIG_TOPIC)
# TrackStatus.msg constants (evader_interfaces).
TRACK_ACQUIRING = 0
TRACK_LOCKED = 1
TRACK_COASTING = 2
TRACK_LOST = 3

_KIND_TOPIC = {
    "camera": "/uav/bore_ir/camera_info",
    "static": "/tf_static",
    "tf": "/tf",
    "rc": "/ugv/mavros/rc/in",
    "obs": "/uav/beacon/observation",
    "odom": "/ugv/odom",
    "cmd": "/uav/mavros/setpoint_velocity/cmd_vel",
    "track": TRACK_STATUS_TOPIC,
    "run_stats": RUN_STATS_TOPIC,
}


def session_stamp(stem: str) -> str:
    """The session stamp in a bag name, with ``.zstd``, ``.mcap``, ``_0`` and ``_sim_session`` removed."""
    name = stem
    for ext in (".zstd", ".mcap"):
        if name.endswith(ext):
            name = name[: -len(ext)]
    if name.endswith("_0"):
        name = name[:-2]
    suffix = "_sim_session"
    if name.endswith(suffix):
        name = name[: -len(suffix)]
    return name


def empty_record(source: str) -> dict:
    """The message record before any stream is filled."""
    return {
        "camera": None,
        "static": {},
        "tf": [],
        "rc": [],
        "obs": [],
        "odom": [],
        "cmd": [],
        "track": [],
        "run_stats": [],
        "params": [],
        "truth": [],
        "resolved_config": {},
        "topics": set(),
        "read": "",
        "source": source,
    }


def open_record(path: Path) -> dict:
    """Read ``path``. Raises when the file is missing, unreadable, or not a bag or extract."""
    if not path.is_file():
        raise FileNotFoundError(path)
    name = path.name
    if name.endswith(".mcap") or name.endswith(".mcap.zstd"):
        return read_mcap(path)
    if path.suffix == ".jsonl":
        return read_extract(path)
    raise ValueError(f"{path} is neither an .mcap nor a .jsonl extract")


def read_extract(path: Path) -> dict:
    """One JSON object per line. ``kind`` selects the stream."""
    data = empty_record(str(path))
    data["read"] = "extract"
    for line in path.read_text().splitlines():
        if not line.strip():
            continue
        row = json.loads(line)
        kind = row.pop("kind")
        _take_extract(data, kind, row)
    _finish(data)
    return data


def _mcap_handle(path: Path) -> Any:
    """Open ``path``, streaming through zstd when the name ends in ``.mcap.zstd``."""
    handle = path.open("rb")
    if path.name.endswith(".mcap.zstd"):
        try:
            import zstandard as zstd
        except ImportError as exc:
            handle.close()
            raise ImportError(
                "reading an .mcap.zstd needs zstandard; install requirements.txt"
            ) from exc
        return zstd.ZstdDecompressor().stream_reader(handle)
    return handle


def read_mcap(path: Path) -> dict:
    """Decode the analysis topics. A truncated file keeps every complete record."""
    try:
        from mcap.exceptions import EndOfFile, RecordLengthLimitExceeded
        from mcap.records import Channel, Message, Schema
        from mcap.stream_reader import StreamReader
        from mcap_ros2.decoder import DecoderFactory
    except ImportError as exc:
        raise ImportError(
            "reading an .mcap needs mcap and mcap-ros2-support; install requirements.txt"
        ) from exc

    factory = DecoderFactory()
    schemas: dict = {}
    channels: dict = {}
    data = empty_record(str(path))
    data["read"] = "closed bag"
    wanted = (
        set(CONSISTENCY_TOPICS)
        | set(TRACKING_TOPICS)
        | {
            TRACK_STATUS_TOPIC,
            RUN_STATS_TOPIC,
            *RESOLVED_CONFIG_TOPICS,
        }
    )
    with _mcap_handle(path) as handle:
        reader = StreamReader(handle, validate_crcs=True)
        try:
            for rec in reader.records:
                if isinstance(rec, Schema):
                    schemas[rec.id] = rec
                elif isinstance(rec, Channel):
                    channels[rec.id] = rec
                    data["topics"].add(rec.topic)
                elif isinstance(rec, Message):
                    channel = channels[rec.channel_id]
                    _take_mcap(data, channel, schemas, factory, rec.data, wanted)
        except (EndOfFile, RecordLengthLimitExceeded, struct.error):
            data["read"] = "stopped at a truncated record; the file has no footer"
    _finish(data)
    return data


def iter_mcap_images(
    path: Path,
    topic: str = "/uav/bore_ir/image_raw",
    *,
    stride: int = 3,
) -> Iterator[tuple[int, Any]]:
    """Yield ``(stamp_ns, mono8 ndarray)`` for one image topic.

    Does not load the whole bag. ``stride`` keeps every Nth frame (default 3 ≈
    drop two-thirds) so camera/detector checks stay cheap; use ``stride=1`` for
    every recorded frame. The bag on disk is unchanged.
    """
    try:
        import numpy as np
        from mcap.exceptions import EndOfFile, RecordLengthLimitExceeded
        from mcap.records import Channel, Message, Schema
        from mcap.stream_reader import StreamReader
        from mcap_ros2.decoder import DecoderFactory
    except ImportError as exc:
        raise ImportError(
            "reading an .mcap needs mcap, mcap-ros2-support, and numpy; install requirements.txt"
        ) from exc

    keep_every = max(1, int(stride))
    factory = DecoderFactory()
    schemas: dict = {}
    channels: dict = {}
    seen = 0
    with _mcap_handle(path) as handle:
        reader = StreamReader(handle, validate_crcs=True)
        try:
            for rec in reader.records:
                if isinstance(rec, Schema):
                    schemas[rec.id] = rec
                elif isinstance(rec, Channel):
                    channels[rec.id] = rec
                elif isinstance(rec, Message):
                    channel = channels[rec.channel_id]
                    if channel.topic != topic:
                        continue
                    # Count every image on the topic, decode only the kept samples.
                    keep = seen % keep_every == 0
                    seen += 1
                    if not keep:
                        continue
                    schema = schemas[channel.schema_id]
                    decoder = factory.decoder_for(channel.message_encoding, schema)
                    msg = decoder(rec.data)
                    encoding = str(getattr(msg, "encoding", ""))
                    if encoding not in ("mono8", "8UC1"):
                        continue
                    height = int(msg.height)
                    width = int(msg.width)
                    step = int(msg.step)
                    img = np.frombuffer(msg.data, dtype=np.uint8).reshape(height, step)[:, :width]
                    yield _nsec(msg.header.stamp), img.copy()
        except (EndOfFile, RecordLengthLimitExceeded, struct.error):
            return


def _take_mcap(
    data: dict, channel: object, schemas: dict, factory: object, payload: bytes, wanted: set[str]
) -> None:
    topic = channel.topic
    if topic not in wanted and not _is_param(topic) and not _is_truth(topic):
        return
    decoder = factory.decoder_for(channel.message_encoding, schemas[channel.schema_id])
    msg = decoder(payload)
    if _is_param(topic):
        _take_param_event(data, msg)
    elif _is_truth(topic):
        _take_truth_msg(data, msg)
    else:
        _take_topic(data, topic, msg)


def _is_param(topic: str) -> bool:
    return topic == "/parameter_events" or topic.endswith("/parameter_events")


def _is_truth(topic: str) -> bool:
    return topic == "/truth" or topic.endswith("/truth")


def _take_param_event(data: dict, msg: object) -> None:
    node = str(getattr(msg, "node", ""))
    for group in ("new_parameters", "changed_parameters"):
        for param in getattr(msg, group, []) or []:
            data["params"].append(
                {"node": node, "name": str(param.name), "value": _param_value(param.value)}
            )


def _param_value(value: object) -> object:
    """A rcl ParameterValue, or the plain value an extract already stored."""
    kind = int(getattr(value, "type", 0) or 0)
    field = {
        1: "bool_value",
        2: "integer_value",
        3: "double_value",
        4: "string_value",
        6: "bool_array_value",
        7: "integer_array_value",
        8: "double_array_value",
        9: "string_array_value",
    }.get(kind)
    if field is None:
        return value
    raw = getattr(value, field)
    return list(raw) if kind >= 6 else raw


def _take_truth_msg(data: dict, msg: object) -> None:
    text = getattr(msg, "data", None)
    if not isinstance(text, str):
        return
    row = normalize_truth_row(json.loads(text))
    if is_truth_row(row):
        data["truth"].append(row)


def _take_topic(data: dict, topic: str, msg: object) -> None:
    if topic == "/uav/bore_ir/camera_info" and data["camera"] is None:
        k = list(msg.k)
        data["camera"] = {
            "width": int(msg.width),
            "height": int(msg.height),
            "fx": float(k[0]),
            "fy": float(k[4]),
            "cx": float(k[2]),
            "cy": float(k[5]),
            "frame_id": msg.header.frame_id,
        }
    elif topic == "/tf_static":
        for tr in msg.transforms:
            quat, pos = tr.transform.rotation, tr.transform.translation
            data["static"][tr.child_frame_id] = {
                "parent": tr.header.frame_id,
                "xyz": [float(pos.x), float(pos.y), float(pos.z)],
                "quat": [float(quat.x), float(quat.y), float(quat.z), float(quat.w)],
            }
    elif topic == "/tf":
        for tr in msg.transforms:
            if tr.header.frame_id != "map" or tr.child_frame_id != "uav/base_link":
                continue
            quat, pos = tr.transform.rotation, tr.transform.translation
            data["tf"].append(
                {
                    "t_ns": _nsec(tr.header.stamp),
                    "xyz": [float(pos.x), float(pos.y), float(pos.z)],
                    "quat": [float(quat.x), float(quat.y), float(quat.z), float(quat.w)],
                }
            )
    elif topic == "/ugv/mavros/rc/in":
        data["rc"].append(
            {"t_ns": _nsec(msg.header.stamp), "channels": [int(c) for c in msg.channels]}
        )
    elif topic == "/uav/beacon/observation":
        pose = msg.pose.pose
        data["obs"].append(
            {
                "t_ns": _nsec(msg.header.stamp),
                "frame_id": msg.header.frame_id,
                "centroids": [[float(c.x), float(c.y)] for c in msg.centroids_px],
                "led_ids": [int(i) for i in msg.led_ids],
                "pose_valid": bool(msg.pose_valid),
                "pose_xyz": [
                    float(pose.position.x),
                    float(pose.position.y),
                    float(pose.position.z),
                ],
                "pose_quat": [
                    float(pose.orientation.x),
                    float(pose.orientation.y),
                    float(pose.orientation.z),
                    float(pose.orientation.w),
                ],
            }
        )
    elif topic == "/ugv/odom":
        pos, quat = msg.pose.pose.position, msg.pose.pose.orientation
        cov0 = float(msg.twist.covariance[0])
        speed = float(msg.twist.twist.linear.x) if cov0 >= 0.0 else math.nan
        data["odom"].append(
            {
                "t_ns": _nsec(msg.header.stamp),
                "xyz": [float(pos.x), float(pos.y), float(pos.z)],
                "yaw": _yaw(quat.x, quat.y, quat.z, quat.w),
                "speed": speed,
            }
        )
    elif topic == "/uav/mavros/setpoint_velocity/cmd_vel":
        twist = msg.twist
        data["cmd"].append(
            {
                "t_ns": _nsec(msg.header.stamp),
                "uvw": [
                    float(twist.linear.x),
                    float(twist.linear.y),
                    float(twist.linear.z),
                    float(twist.angular.z),
                ],
            }
        )
    elif topic == TRACK_STATUS_TOPIC:
        stamp = msg.header.stamp
        since = getattr(msg, "time_since_fix", None)
        since_s = math.nan
        if since is not None:
            since_s = float(since.sec) + float(since.nanosec) * 1e-9
        data["track"].append(
            {
                "t_ns": _nsec(stamp),
                "state": int(msg.state),
                "time_since_fix_s": since_s,
                "height_above_beacon_m": float(msg.height_above_beacon_m),
                "height_variance_m2": float(msg.height_variance_m2),
            }
        )
    elif topic in RESOLVED_CONFIG_TOPICS:
        data["resolved_config"][topic] = json.loads(msg.data)
    elif topic == RUN_STATS_TOPIC:
        from evader_py.estimation.run_stats import LEGACY_ID_MAP

        data["run_stats"].append(
            {
                "t_ns": _nsec(msg.header.stamp),
                "name": [LEGACY_ID_MAP.get(str(n), str(n)) for n in msg.name],
                "value": [float(v) for v in msg.value],
                "status": [str(s) for s in msg.status],
                "source": [str(s) for s in msg.source],
            }
        )


def _take_extract(data: dict, kind: str, row: dict) -> None:
    if kind == "present":
        data["topics"].add(row["topic"])
    elif kind == "param":
        data["params"].append(
            {"node": row.get("node", ""), "name": row["name"], "value": row["value"]}
        )
    elif kind == "run_stats":
        data["run_stats"].append(row)
        data["topics"].add(RUN_STATS_TOPIC)
    elif kind == "truth":
        data["truth"].append(row)
    elif kind == "resolved_config":
        data["resolved_config"][row["topic"]] = row["config"]
        data["topics"].add(row["topic"])
    elif kind == "camera":
        data["camera"] = row
        data["topics"].add(_KIND_TOPIC[kind])
    elif kind == "static":
        child = row.pop("child")
        data["static"][child] = row
        data["topics"].add(_KIND_TOPIC[kind])
    elif kind == "meta":
        return
    elif kind in _KIND_TOPIC:
        data[kind].append(row)
        data["topics"].add(_KIND_TOPIC[kind])
    else:
        raise ValueError(f"unknown extract kind {kind}")


def _finish(data: dict) -> None:
    for key in ("tf", "rc", "obs", "odom", "cmd", "track", "run_stats", "truth"):
        data[key].sort(key=lambda row: row.get("t_ns", row.get("sim_time", 0.0)))
    kept = {row["t_ns"]: row for row in data["tf"]}
    data["tf"] = [kept[stamp] for stamp in sorted(kept)]


def _nsec(stamp: object) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
