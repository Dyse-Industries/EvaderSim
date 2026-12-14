"""Keep the Gazebo sim camera framed on the quad and rover.

Sim-only. Subscribes to /world/<world>/pose/info, computes a look-at pose that
fits both models, and updates the simcam model through a persistent
``Node.request`` on ``/world/<world>/set_pose`` (not a per-tick ``gz service``
CLI, which floods Gazebo with ``Host unreachable`` replies).

Transport callbacks only enqueue. One owner loop drains the mailbox and owns
all mutable state (no locks).

    python3 -m evadersim_py.gz_follow_camera --world air_ground
"""

from __future__ import annotations

import argparse
import logging
import math
import queue
import sys
import time
from typing import Any

log = logging.getLogger(__name__)

Vec3 = tuple[float, float, float]
POSE = "pose"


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


def framing_pose(  # noqa: PLR0913
    quad: Vec3 | None,
    rover: Vec3 | None,
    *,
    min_span_m: float = 5.0,
    height_above_m: float = 12.0,
    height_gain: float = 0.35,
    left_m: float = 8.0,
    left_gain: float = 0.25,
    back_m: float = 4.0,
    back_gain: float = 0.15,
) -> tuple[float, float, float, float, float, float]:
    """Return simcam pose (x, y, z, roll, pitch, yaw) in ENU that frames the models.

    The camera sits above and to the left of the quad (west of the quad→rover line when
    both are present), looking down at their midpoint. Gazebo cameras look along +X.
    """
    pts = [p for p in (quad, rover) if p is not None]
    if not pts:
        # Above and west of the origin, pitched down toward the pad.
        # Gazebo RPY: positive pitch aims +X toward -Z (down); see iris_downcam.
        return (-8.0, -4.0, 25.0, 0.0, math.radians(55.0), math.radians(25.0))
    mx = sum(p[0] for p in pts) / len(pts)
    my = sum(p[1] for p in pts) / len(pts)
    mz = sum(p[2] for p in pts) / len(pts)
    span = math.hypot(pts[0][0] - pts[1][0], pts[0][1] - pts[1][1]) if len(pts) == 2 else 0.0
    span = max(span, min_span_m)
    # Anchor on the quad when present so the view stays above it as it climbs.
    ax, ay, _az = quad if quad is not None else pts[0]
    if quad is not None and rover is not None:
        fx, fy = rover[0] - quad[0], rover[1] - quad[1]
    else:
        fx, fy = 0.0, 1.0
    flen = math.hypot(fx, fy)
    if flen < 1e-6:
        fx, fy, flen = 0.0, 1.0, 1.0
    fx, fy = fx / flen, fy / flen
    # Left of the facing direction in ENU (CCW from above).
    lx, ly = -fy, fx
    left = left_m + left_gain * span
    back = back_m + back_gain * span
    cx = ax - back * fx + left * lx
    cy = ay - back * fy + left * ly
    top = max(p[2] for p in pts)
    cz = top + height_above_m + height_gain * span
    dx, dy, dz = mx - cx, my - cy, mz - cz
    yaw = math.atan2(dy, dx)
    # World look vector is (dx, dy, dz). After yaw, body +X gets world Z = -sin(pitch),
    # so pitch = atan2(-dz, horiz): target below ⇒ positive pitch ⇒ look down.
    pitch = math.atan2(-dz, math.hypot(dx, dy))
    return cx, cy, cz, 0.0, pitch, yaw


def set_model_pose(
    node: Any,
    world: str,
    name: str,
    xyzrpy: tuple[float, float, float, float, float, float],
    *,
    timeout_ms: int = 500,
) -> bool:
    """Move one model via the persistent transport node.

    Uses ``Node.request`` instead of spawning ``gz service`` each tick. A new
    CLI process per update joins discovery, exits before the reply, and leaves
    Gazebo logging ``Host unreachable`` while the sim stalls.
    """
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_pb2 import Pose

    x, y, z, roll, pitch, yaw = xyzrpy
    qx, qy, qz, qw = rpy_to_quat(roll, pitch, yaw)
    req = Pose()
    req.name = name
    req.position.x = x
    req.position.y = y
    req.position.z = z
    req.orientation.x = qx
    req.orientation.y = qy
    req.orientation.z = qz
    req.orientation.w = qw
    ok, rep = node.request(f"/world/{world}/set_pose", req, Pose, Boolean, timeout_ms)
    return bool(ok and getattr(rep, "data", False))


def _drain(inbox: queue.SimpleQueue) -> list[Any]:
    """Take one blocking Pose_V, then coalesce whatever else is waiting."""
    items = [inbox.get(timeout=1.0)]
    while True:
        try:
            items.append(inbox.get_nowait())
        except queue.Empty:
            return items


def main() -> None:
    """Follow quad and rover poses and keep simcam framed on them."""
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--world", default="air_ground")
    ap.add_argument("--model", default="simcam")
    ap.add_argument("--quad", default="quad")
    ap.add_argument("--rover", default="rover")
    ap.add_argument("--period", type=float, default=0.2, help="min seconds between pose updates")
    args = ap.parse_args()

    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node

    inbox: queue.SimpleQueue[Any] = queue.SimpleQueue()
    latest: dict[str, Vec3 | None] = {args.quad: None, args.rover: None}
    last_send = 0.0
    failures = 0

    node = Node()
    topic = f"/world/{args.world}/pose/info"
    if not node.subscribe(Pose_V, topic, inbox.put):
        raise SystemExit(f"cannot subscribe to {topic}")
    log.info(
        "framing %s/%s -> %s from %s every %.2f s",
        args.quad,
        args.rover,
        args.model,
        topic,
        args.period,
    )

    try:
        while True:
            try:
                batch = _drain(inbox)
            except queue.Empty:
                continue
            for msg in batch:
                for p in msg.pose:
                    if p.name in latest:
                        latest[p.name] = (p.position.x, p.position.y, p.position.z)
            now = time.monotonic()
            if now - last_send < args.period:
                continue
            last_send = now
            quad, rover = latest[args.quad], latest[args.rover]
            if quad is None and rover is None:
                continue
            if set_model_pose(node, args.world, args.model, framing_pose(quad, rover)):
                failures = 0
                continue
            failures += 1
            if failures == 1 or failures % 25 == 0:
                log.warning("set_pose failed (%d)", failures)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
