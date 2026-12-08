#!/usr/bin/env python
"""Replay the IR measurement model on a bag: compare every recorded frame, and upsample.

Two outputs, both from one pass over the bag:

- **Comparison** (``ir_compare.jsonl``, ``ir_compare_summary.json``). Each recorded bore IR
  frame against the reproduction at the replayed filter's post-update pose for that frame
  (:func:`evader_py.estimation.ir_reproduction.compare_leds`): per LED, the centroid offset
  (location) and the measured over predicted area at that depth (intensity and distance).
  The summary gives the offset statistics and the log-log slope of measured area against
  depth, which the model says is -2.
- **Upsampled reproduction** (``ir_reproduction.mcap``, optional). ``/uav/bore_ir/reproduction``
  at every ``/uav/bore_ir/camera_info`` stamp, from the rover estimate the node published on
  ``/ugv/odom`` at or before that stamp, carried to the stamp at its speed and yaw. Open it
  next to the bag. It is model output: never a measurement, never an input to scoring.
"""

from __future__ import annotations

import bisect
import json
import logging
import math
import struct
from pathlib import Path
from typing import Any

import numpy as np

from evader_py.estimation.ir_reproduction import LedSpotModel, compare_leds, render_ir
from evader_py.host.analyze.bag_filter_replay import _camera_at
from evader_py.host.analyze.companion_bag_reader import _mcap_handle, _nsec

log = logging.getLogger(__name__)

IMAGE_TOPIC = "/uav/bore_ir/image_raw"
INFO_TOPIC = "/uav/bore_ir/camera_info"
OUT_TOPIC = "/uav/bore_ir/reproduction"
MATCH_NS = 1_000_000  # a replayed estimate belongs to a frame within 1 ms of its stamp


def write_ir_replay(
    bag: Path,
    data: dict,
    bundle: dict,
    dest: Path,
    *,
    upsample: bool,
    model: LedSpotModel | None = None,
) -> dict:
    """Write the comparison (and with ``upsample`` the reproduction MCAP) into ``dest``.

    ``data`` is the bag record (``open_record``); ``bundle`` is ``build_p1_bundle``'s output,
    whose estimates and inputs carry the post-update pose and the camera pose per frame.
    Returns the summary.
    """
    model = model or LedSpotModel()
    geometry = bundle["geometry"]
    layout = np.asarray(bundle["layout"], float)
    height_m = float(bundle["params"]["beacon_height_m"])
    frames = _replayed_frames(bundle)
    frame_id = data["obs"][0]["frame_id"] if data["obs"] else None
    odom = sorted(data["odom"], key=lambda row: row["t_ns"])
    odom_t = [row["t_ns"] for row in odom]
    writer = _ReproductionWriter(dest / "ir_reproduction.mcap") if upsample else None
    rows: list[dict] = []
    for kind, t_ns, payload in _stream(bag):
        if kind == "schema" and writer is not None:
            writer.schema(payload)
        elif kind == "image":
            rows.extend(_compare(t_ns, payload, frames, layout, height_m, geometry, model))
        elif kind == "info" and writer is not None and frame_id is not None:
            pose = _odom_pose_at(odom, odom_t, t_ns)
            cam = _camera_at(data, frame_id, t_ns)
            if pose is None or cam is None:
                continue
            rotation, translation, _ = cam
            image, _ = render_ir(pose, layout, height_m, translation, rotation, geometry, model)
            writer.write(t_ns, frame_id, image)
    if writer is not None:
        writer.close()
    summary = summarize(rows)
    summary["reproduction_frames"] = 0 if writer is None else writer.count
    (dest / "ir_compare.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    (dest / "ir_compare_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def _replayed_frames(bundle: dict) -> tuple[list[int], list[tuple]]:
    """Stamps and (pose, camera position, camera rotation) of the replayed filter rows."""
    stamps, views = [], []
    for est, inp in zip(bundle["estimates"], bundle["inputs"], strict=True):
        x, y, yaw = (float(v) for v in est["mean"][:3])
        stamps.append(round(float(est["t"]) * 1e9))
        views.append(
            (
                (x, y, yaw),
                np.asarray(inp["camera_position_m"], float),
                np.asarray(inp["camera_rotation_3x3"], float).reshape(3, 3),
            )
        )
    return stamps, views


def _compare(
    t_ns: int,
    real: np.ndarray,
    frames: tuple[list[int], list[tuple]],
    layout: np.ndarray,
    height_m: float,
    geometry: object,
    model: LedSpotModel,
) -> list[dict]:
    stamps, views = frames
    i = bisect.bisect_left(stamps, t_ns)
    near = [j for j in (i - 1, i) if 0 <= j < len(stamps) and abs(stamps[j] - t_ns) <= MATCH_NS]
    if not near:
        return []
    pose, position, rotation = views[near[0]]
    _, leds = render_ir(pose, layout, height_m, position, rotation, geometry, model)
    return [
        {
            "t_ns": t_ns,
            "led_id": c.led_id,
            "depth_m": c.depth_m,
            "predicted_area_px": c.predicted_area_px,
            "measured_area_px": c.measured_area_px,
            "area_ratio": c.area_ratio,
            "offset_px": [_num(c.offset_px[0]), _num(c.offset_px[1])],
        }
        for c in compare_leds(real, leds, model)
    ]


def summarize(rows: list[dict]) -> dict:
    """Location and brightness statistics over every compared LED.

    ``seen``: LEDs with any light in their window. ``area_depth_slope``: least-squares slope
    of log measured area against log depth over the seen LEDs; the model's is -2.
    """
    seen = [r for r in rows if r["offset_px"][0] is not None and r["measured_area_px"] > 0.0]
    out: dict[str, Any] = {
        "frames": len({r["t_ns"] for r in rows}),
        "leds_predicted": len(rows),
        "leds_seen": len(seen),
    }
    if not seen:
        return out
    offsets = np.array([math.hypot(*r["offset_px"]) for r in seen])
    ratios = np.array([r["area_ratio"] for r in seen])
    depths = np.array([r["depth_m"] for r in seen])
    areas = np.array([r["measured_area_px"] for r in seen])
    out["offset_px"] = _stats(offsets)
    out["area_ratio"] = _stats(ratios)
    out["depth_m"] = {"min": float(depths.min()), "max": float(depths.max())}
    if depths.max() / depths.min() > 1.2:
        slope = float(np.polyfit(np.log(depths), np.log(areas), 1)[0])
        out["area_depth_slope"] = {"measured": slope, "model": -2.0}
    return out


def _stats(values: np.ndarray) -> dict:
    return {
        "median": float(np.median(values)),
        "p95": float(np.percentile(values, 95)),
        "max": float(values.max()),
    }


def _num(value: float) -> float | None:
    return float(value) if math.isfinite(value) else None


def _odom_pose_at(odom: list[dict], stamps: list[int], t_ns: int) -> tuple | None:
    """The published estimate at or before ``t_ns``, carried to ``t_ns`` at its speed."""
    i = bisect.bisect_right(stamps, t_ns) - 1
    if i < 0:
        return None
    row = odom[i]
    dt = (t_ns - row["t_ns"]) * 1e-9
    if dt > 0.2:
        return None  # the estimator was not publishing: no estimate to draw
    speed = row["speed"] if math.isfinite(row["speed"]) else 0.0
    yaw = row["yaw"]
    x = row["xyz"][0] + speed * math.cos(yaw) * dt
    y = row["xyz"][1] + speed * math.sin(yaw) * dt
    return (x, y, yaw)


def _stream(bag: Path):  # noqa: ANN202
    """Yield ``("schema", 0, text)``, then ``("image", t, mono8)`` and ``("info", t, None)``."""
    from mcap.exceptions import EndOfFile, RecordLengthLimitExceeded
    from mcap.records import Channel, Message, Schema
    from mcap.stream_reader import StreamReader
    from mcap_ros2.decoder import DecoderFactory

    factory = DecoderFactory()
    schemas: dict = {}
    channels: dict = {}
    sent_schema = False
    with _mcap_handle(bag) as handle:
        reader = StreamReader(handle, validate_crcs=True)
        try:
            for rec in reader.records:
                if isinstance(rec, Schema):
                    schemas[rec.id] = rec
                    if rec.name == "sensor_msgs/msg/Image" and not sent_schema:
                        sent_schema = True
                        yield "schema", 0, rec.data.decode()
                elif isinstance(rec, Channel):
                    channels[rec.id] = rec
                elif isinstance(rec, Message):
                    channel = channels[rec.channel_id]
                    if channel.topic not in (IMAGE_TOPIC, INFO_TOPIC):
                        continue
                    schema = schemas[channel.schema_id]
                    msg = factory.decoder_for(channel.message_encoding, schema)(rec.data)
                    t_ns = _nsec(msg.header.stamp)
                    if channel.topic == INFO_TOPIC:
                        yield "info", t_ns, None
                    elif str(msg.encoding) in ("mono8", "8UC1"):
                        img = np.frombuffer(msg.data, dtype=np.uint8)
                        img = img.reshape(int(msg.height), int(msg.step))[:, : int(msg.width)]
                        yield "image", t_ns, img
        except (EndOfFile, RecordLengthLimitExceeded, struct.error):
            return


class _ReproductionWriter:
    """``/uav/bore_ir/reproduction`` frames into an MCAP, with the bag's own Image schema."""

    def __init__(self, path: Path) -> None:
        from mcap_ros2.writer import Writer

        self.handle = path.open("wb")
        self.writer = Writer(self.handle)
        self.registered = None
        self.count = 0
        self.dropped = 0

    def schema(self, text: str) -> None:
        self.registered = self.writer.register_msgdef("sensor_msgs/msg/Image", text)

    def write(self, t_ns: int, frame_id: str, image: np.ndarray) -> None:
        if self.registered is None:
            self.dropped += 1  # the Image schema comes before any message that uses it
            return
        message = {
            "header": {
                "stamp": {"sec": t_ns // 1_000_000_000, "nanosec": t_ns % 1_000_000_000},
                "frame_id": frame_id,
            },
            "height": image.shape[0],
            "width": image.shape[1],
            "encoding": "mono8",
            "is_bigendian": 0,
            "step": image.shape[1],
            "data": image.tobytes(),
        }
        self.writer.write_message(OUT_TOPIC, self.registered, message, t_ns, t_ns)
        self.count += 1

    def close(self) -> None:
        if self.dropped:
            log.error("ir replay: no Image schema in the bag; %d frames not written", self.dropped)
        self.writer.finish()
        self.handle.close()
