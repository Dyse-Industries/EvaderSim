"""Goal builders for SITL and replay scenarios."""

from __future__ import annotations

import math
from typing import Any

SWEEP_SHAPES = ("rectangle", "triangle", "asterisk")
SWEEP_SIZES = {"small": 4.0, "medium": 8.0, "large": 12.0}
SWEEP_SPEEDS = {"slow": 0.8, "nominal": 1.5, "fast": 2.4}


def _shape_points(shape: str, size_m: float, seed: int) -> list[tuple[float, float]]:
    if shape == "rectangle":
        return [
            (size_m / 2.0, -size_m / 2.0),
            (size_m / 2.0, size_m / 2.0),
            (-size_m / 2.0, size_m / 2.0),
            (-size_m / 2.0, -size_m / 2.0),
        ]
    if shape == "triangle":
        return [
            (size_m / 2.0, 0.0),
            (-size_m / 2.0, size_m / 2.0),
            (-size_m / 2.0, -size_m / 2.0),
        ]
    if shape == "asterisk":
        pts: list[tuple[float, float]] = []
        for k in range(6):
            angle = k * math.pi / 3.0 + (seed % 7) * 0.05
            pts.append((size_m / 2.0 * math.cos(angle), size_m / 2.0 * math.sin(angle)))
            pts.append((0.0, 0.0))
        return pts
    raise ValueError(f"unknown shape: {shape!r}")


class GoalBuilder:
    """Factory methods for scenario goal tuples."""

    @staticmethod
    def smoke() -> tuple[dict[str, Any], ...]:
        """Link-only smoke check."""
        return ({"name": "link", "timestamp": 0.0, "content": {}},)

    @staticmethod
    def guidance(
        shape: str,
        size_label: str,
        speed_label: str,
        *,
        pose: dict[str, float] | None = None,
        seed: int = 0,
    ) -> tuple[dict[str, Any], ...]:
        """Build the (follow, drive_path) goal tuple with a feasible [x, y, v] trajectory."""
        size_m = SWEEP_SIZES[size_label]
        speed_mps = SWEEP_SPEEDS[speed_label]
        origin_n = float((pose or {}).get("n", 0.0))
        origin_e = float((pose or {}).get("e", 0.0))
        pts = _shape_points(shape, size_m, seed)
        trajectory = [[origin_n + dn, origin_e + de, speed_mps] for dn, de in pts]
        return (
            {"name": "follow", "timestamp": 0.0, "content": {}},
            {
                "name": "drive_path",
                "timestamp": 0.0,
                "content": {"trajectory": trajectory},
            },
        )

    @staticmethod
    def launch_land(*, z_m: float, hold_s: float = 0.0) -> tuple[dict[str, Any], ...]:
        """Climb to z_m and hold, then land. No follow and no rover drive."""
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
            {"name": "land", "timestamp": 0.0, "content": {}},
        )
