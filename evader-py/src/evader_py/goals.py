"""Goal builders for SITL and replay scenarios."""

from __future__ import annotations

import math
from collections.abc import Sequence

import numpy as np

SWEEP_SHAPES = ("rectangle", "triangle", "asterisk", "figure8")
SWEEP_SIZES = {"small": 4.0, "medium": 8.0, "large": 12.0}
SWEEP_SPEEDS = {"slow": 0.8, "nominal": 1.5, "fast": 2.4}


def make_shape(shape: str, size_m: float, seed: int) -> list[tuple[float, float]]:
    """Generates a shape centered at the origin, rotated deterministically for non-zero seeds."""
    if shape == "rectangle":
        pts = [
            (size_m / 2.0, -size_m / 2.0),
            (size_m / 2.0, size_m / 2.0),
            (-size_m / 2.0, size_m / 2.0),
            (-size_m / 2.0, -size_m / 2.0),
        ]
    elif shape == "triangle":
        pts = [
            (size_m / 2.0, 0.0),
            (-size_m / 2.0, size_m / 2.0),
            (-size_m / 2.0, -size_m / 2.0),
        ]
    elif shape == "asterisk":
        pts = []
        for k in range(6):
            angle = k * math.pi / 3.0
            pts.append((size_m / 2.0 * math.cos(angle), size_m / 2.0 * math.sin(angle)))
            pts.append((0.0, 0.0))
    elif shape == "figure8":
        half = size_m / 2.0
        n = 16
        pts = [
            (
                half * math.sin(2.0 * math.pi * k / n),
                half * math.sin(2.0 * math.pi * k / n) * math.cos(2.0 * math.pi * k / n),
            )
            for k in range(1, n + 1)
        ]
    else:
        raise ValueError(f"unknown shape: {shape!r}")
    if not seed:
        return pts
    theta = 2.0 * math.pi * ((seed * 0.6180339887498949) % 1.0)
    c, s = math.cos(theta), math.sin(theta)
    rot = np.asarray(pts, dtype=float) @ np.array([[c, s], [-s, c]])
    return [(float(dn), float(de)) for dn, de in rot]


def shape_enu_waypoints(
    shape: str,
    size_label: str,
    speed_label: str,
    *,
    origin_x: float = 0.0,
    origin_y: float = 0.0,
    seed: int = 0,
) -> tuple[list[float], list[float], list[float]]:
    """Build ENU ``(x, y, v)`` waypoints for a sweep shape anchored at ``(origin_x, origin_y)``.

    Matches ``GoalBuilder.guidance`` + ``enu_drive`` for ``pose={"n": origin_y, "e": origin_x}``.
    """
    if size_label not in SWEEP_SIZES:
        raise ValueError(f"unknown size: {size_label!r}")
    if speed_label not in SWEEP_SPEEDS:
        raise ValueError(f"unknown speed: {speed_label!r}")
    ox, oy = float(origin_x), float(origin_y)
    if not (math.isfinite(ox) and math.isfinite(oy)):
        raise ValueError("origin_x and origin_y must be finite")
    size_m = SWEEP_SIZES[size_label]
    speed_mps = SWEEP_SPEEDS[speed_label]
    pts = make_shape(shape, size_m, int(seed))
    xs = [ox, *(ox + de for _dn, de in pts)]
    ys = [oy, *(oy + dn for dn, _de in pts)]
    vs = [speed_mps] * len(xs)
    return xs, ys, vs


def enu_drive(
    pose: dict[str, float],
    trajectory: Sequence[Sequence[float]],
    speed_mps: float,
    distance_m: float = 4.0,
) -> tuple[list[float], list[float], list[float], float]:
    """Map north/east samples to a DriveTrajectory in ENU.

    ``trajectory`` rows are ``(north, east)`` or ``(north, east, speed)``. The
    spawn point is prepended. ``x`` is east and ``y`` is north. The course is
    ENU (0 along +x) from the spawn NED yaw. An empty trajectory is one
    ``distance_m`` leg along the spawn heading.
    """
    n0 = float(pose.get("n", 0.0))
    e0 = float(pose.get("e", 0.0))
    yaw = math.radians(float(pose.get("yaw_deg", 0.0)))
    north = [n0]
    east = [e0]
    speeds = [float(speed_mps)]
    for pt in trajectory:
        north.append(float(pt[0]))
        east.append(float(pt[1]))
        speeds.append(float(pt[2]) if len(pt) > 2 else float(speed_mps))
    if len(north) < 2:
        north.append(n0 + float(distance_m) * math.cos(yaw))
        east.append(e0 + float(distance_m) * math.sin(yaw))
        speeds.append(float(speed_mps))
    return east, north, speeds, math.pi / 2.0 - yaw


class GoalBuilder:
    """Factory methods for scenario goal tuples."""

    @staticmethod
    def build(name: str, pose: dict[str, float] | None = None) -> tuple:
        """String based constructor for Goals."""
        if name == "smoke":
            return GoalBuilder.smoke(pose)
        elif name == "launch":
            return GoalBuilder.launch_land(z_m=2.0)
        elif name == "latch":
            return GoalBuilder.latch(pose)
        elif name == "sim":
            return ()  # The operator starts the follow from the operator page.
        return GoalBuilder.guidance("rectangle", "small", "nominal", pose=pose, seed=0)

    @staticmethod
    def smoke(pose: dict[str, float] | None = None) -> tuple:
        """Link-only smoke check: the FCU link is up and both goal servers offer their actions."""
        return ({"name": "link", "timestamp": 0.0, "content": {}},)

    @staticmethod
    def guidance(
        shape: str,
        size_label: str,
        speed_label: str,
        *,
        pose: dict[str, float] | None = None,
        seed: int = 0,
    ) -> tuple:
        """Build the (follow, drive_path) goal tuple with a feasible [x, y, v] trajectory."""
        size_m = SWEEP_SIZES[size_label]
        speed_mps = SWEEP_SPEEDS[speed_label]
        origin_n = float((pose or {}).get("n", 0.0))
        origin_e = float((pose or {}).get("e", 0.0))
        pts = make_shape(shape, size_m, seed)
        trajectory = [[origin_n + dn, origin_e + de, speed_mps] for dn, de in pts]
        return (
            {"name": "follow", "timestamp": 0.0, "content": {}},
            {
                "name": "drive_path",
                "timestamp": 0.0,
                "content": {
                    "trajectory": trajectory,
                    "shape": shape,
                    "size_label": size_label,
                    "speed_label": speed_label,
                    "size_m": size_m,
                    "speed_mps": speed_mps,
                    "seed": seed,
                },
            },
        )

    @staticmethod
    def launch_land(*, z_m: float, hold_s: float = 0.0) -> tuple:
        """One HoverAt. The quad server launches and leaves the quad hovering."""
        if not math.isfinite(z_m) or z_m <= 0.0:
            raise ValueError(f"launch height must be positive, got {z_m}")
        if not math.isfinite(hold_s) or hold_s < 0.0:
            raise ValueError(f"hold_s must be non-negative, got {hold_s}")
        return (
            {
                "name": "hover_at",
                "timestamp": 0.0,
                "content": {"z": z_m, "hold_s": hold_s},
            },
        )

    @staticmethod
    def latch(pose: dict[str, float] | None = None) -> tuple:
        """Each latch blocks only that vehicle. The other vehicle's goal is admitted.

        The hover is at 15 m so the beacon detector sees the rover and the estimator publishes
        ``/ugv/odom`` before the final drive. After the hover finishes, the quad latch is asserted and ``expect_phase``
        is idle: the latch stops the hold stream the finished hover left up. The open drive is then
        canceled so the run does not end with the rover still driving.
        """
        origin_n = float((pose or {}).get("n", 3.0))
        origin_e = float((pose or {}).get("e", 0.0))
        leg = [[origin_n + 10.0, origin_e, 1.0]]
        return (
            {"name": "set_latch", "timestamp": 0.0, "content": {"vehicle": "ugv", "held": True}},
            {
                "name": "drive_path",
                "timestamp": 0.0,
                "content": {"expect": "reject", "trajectory": leg},
            },
            {
                "name": "hover_at",
                "timestamp": 0.0,
                "content": {"z": 15.0, "hold_s": 0.0, "expect": "accept"},
            },
            {"name": "set_latch", "timestamp": 0.0, "content": {"vehicle": "ugv", "held": False}},
            {
                "name": "set_latch",
                "timestamp": 0.0,
                "content": {"vehicle": "uav", "held": True, "expect_phase": "idle"},
            },
            {
                "name": "hover_at",
                "timestamp": 0.0,
                "content": {"z": 15.0, "hold_s": 0.0, "expect": "reject"},
            },
            {
                "name": "drive_path",
                "timestamp": 0.0,
                "content": {"expect": "accept", "until": "accept", "trajectory": leg},
            },
            {"name": "set_latch", "timestamp": 0.0, "content": {"vehicle": "uav", "held": False}},
            {"name": "cancel", "timestamp": 0.0, "content": {"goal": "drive"}},
        )
