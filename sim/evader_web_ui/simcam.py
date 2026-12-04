"""Keep the Gazebo sim camera framed on the quad and car.

Subscribes to /world/<world>/pose/info, computes a look-at pose that fits both
models, and updates the simcam model through gz set_pose.

    python3 -m evader_web_ui.simcam --world air_ground
"""

from __future__ import annotations

import argparse
import logging
import math
import subprocess
import sys
import threading
import time
from typing import Any

log = logging.getLogger(__name__)

Vec3 = tuple[float, float, float]


def rpy_to_quat(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """Convert roll/pitch/yaw (radians) to a unit quaternion (x, y, z, w)."""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def framing_pose(
    iris: Vec3 | None,
    car: Vec3 | None,
    *,
    min_span_m: float = 5.0,
    dist_gain: float = 1.6,
    dist_pad_m: float = 8.0,
    height_gain: float = 0.45,
    height_pad_m: float = 5.0,
    approach_az_rad: float = math.radians(225.0),
) -> tuple[float, float, float, float, float, float]:
    """Return simcam pose (x, y, z, roll, pitch, yaw) in ENU that frames the models.

    The camera sits south-west of the midpoint, high enough and far enough that both
    vehicles fit, and looks at the midpoint. Gazebo cameras look along +X.
    """
    pts = [p for p in (iris, car) if p is not None]
    if not pts:
        return (-12.0, -10.0, 12.0, 0.0, math.radians(-25.0), math.radians(35.0))
    mx = sum(p[0] for p in pts) / len(pts)
    my = sum(p[1] for p in pts) / len(pts)
    mz = sum(p[2] for p in pts) / len(pts)
    span = math.hypot(pts[0][0] - pts[1][0], pts[0][1] - pts[1][1]) if len(pts) == 2 else 0.0
    span = max(span, min_span_m)
    dist = dist_gain * span + dist_pad_m
    height = max(mz + 3.0, height_gain * span + height_pad_m)
    cx = mx + dist * math.cos(approach_az_rad)
    cy = my + dist * math.sin(approach_az_rad)
    cz = height
    dx, dy, dz = mx - cx, my - cy, mz - cz
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(dz, math.hypot(dx, dy))
    return cx, cy, cz, 0.0, pitch, yaw


def set_model_pose(
    world: str, name: str, xyzrpy: tuple[float, float, float, float, float, float]
) -> bool:
    """Move one model with gz set_pose. True when Gazebo answered yes."""
    x, y, z, roll, pitch, yaw = xyzrpy
    qx, qy, qz, qw = rpy_to_quat(roll, pitch, yaw)
    req = (
        f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
        f"orientation: {{x: {qx}, y: {qy}, z: {qz}, w: {qw}}}"
    )
    try:
        proc = subprocess.run(
            [
                "gz",
                "service",
                "-s",
                f"/world/{world}/set_pose",
                "--reqtype",
                "gz.msgs.Pose",
                "--reptype",
                "gz.msgs.Boolean",
                "--timeout",
                "500",
                "--req",
                req,
            ],
            capture_output=True,
            text=True,
            check=False,
        )
    except FileNotFoundError:
        log.error("simcam: gz is not installed")
        return False
    return proc.returncode == 0 and "true" in (proc.stdout or "").lower()


def main() -> None:
    """Follow iris and car poses and keep simcam framed on them."""
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--world", default="air_ground")
    ap.add_argument("--model", default="simcam")
    ap.add_argument("--quad", default="iris")
    ap.add_argument("--car", default="car")
    ap.add_argument("--period", type=float, default=0.2, help="min seconds between pose updates")
    args = ap.parse_args()

    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node

    latest: dict[str, Vec3 | None] = {args.quad: None, args.car: None}
    lock = threading.Lock()
    last_send = 0.0

    def on_pose(msg: Any) -> None:
        nonlocal last_send
        now = time.monotonic()
        if now - last_send < args.period:
            return
        for p in msg.pose:
            if p.name in latest:
                latest[p.name] = (p.position.x, p.position.y, p.position.z)
        with lock:
            iris = latest[args.quad]
            car = latest[args.car]
        if iris is None and car is None:
            return
        pose = framing_pose(iris, car)
        if set_model_pose(args.world, args.model, pose):
            last_send = now

    node = Node()
    topic = f"/world/{args.world}/pose/info"
    if not node.subscribe(Pose_V, topic, on_pose):
        raise SystemExit(f"simcam: cannot subscribe to {topic}")
    log.info(
        "simcam: framing %s/%s -> %s from %s every %.2f s",
        args.quad,
        args.car,
        args.model,
        topic,
        args.period,
    )
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
