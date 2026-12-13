"""Scenario definition that identifies and configures one orchestrated run."""

from __future__ import annotations

import json
from collections.abc import Iterator
from dataclasses import asdict, dataclass, field
from typing import Any

LIGHTING_PRESETS = ("cave", "normal", "ultra-bright")
SWEEP_ROVER_MODELS = ("rover", "rover_heavy")
SWEEP_WORLDS = ("air_ground", "offroad_drive")
SWEEP_SHAPES = ("rectangle", "triangle", "asterisk")
SWEEP_SIZES = {"small": 4.0, "medium": 8.0, "large": 12.0}
SWEEP_SPEEDS = {"slow": 0.8, "nominal": 1.5, "fast": 2.4}


def _normalize_goal(item: Any) -> dict[str, Any]:
    if isinstance(item, dict):
        return {
            "name": str(item.get("name") or ""),
            "timestamp": float(item.get("timestamp") or 0.0),
            "content": dict(item.get("content") or {}),
        }
    return {"name": str(item), "timestamp": 0.0, "content": {}}


def points_from_shape(shape: str, size_m: float, seed: int) -> list[tuple[float, float]]:
    """Generate points for a shape with a given size and seed."""
    if shape == "rectangle":
        return [
            (size_m / 2.0, size_m / 2.0),
            (-size_m / 2.0, size_m / 2.0),
            (-size_m / 2.0, -size_m / 2.0),
            (size_m / 2.0, -size_m / 2.0),
        ]
    elif shape == "triangle":
        return [
            (0.0, size_m),
            (-size_m / 2.0, -size_m / 2.0),
            (size_m / 2.0, -size_m / 2.0),
        ]
    elif shape == "asterisk":
        return [
            (0.0, size_m),
            (-size_m / 2.0, size_m / 2.0),
            (size_m / 2.0, size_m / 2.0),
            (0.0, 0.0),
            (-size_m / 2.0, -size_m / 2.0),
            (size_m / 2.0, -size_m / 2.0),
        ]
    else:
        raise ValueError(f"unknown shape: {shape!r}")


@dataclass(frozen=True)
class Scenario:
    """name, rover, world, lighting, pose, alt setpoints, and goals for one run."""

    name: str = ""
    rover: str = ""
    world: str = ""
    lighting: str = ""
    pose: dict[str, float] = field(default_factory=dict)
    quad_alt_setpoint_track: float = 0.0
    quad_alt_setpoint_coast: float = 0.0
    goals: tuple[dict[str, Any], ...] = ()

    def to_json(self) -> dict[str, Any]:
        """Serialize to a scenario JSON dict."""
        return asdict(self)

    @classmethod
    def from_json(cls, data: dict[str, Any]) -> Scenario:
        """Load from a scenario JSON dict."""
        raw_pose = data.get("pose") or {}
        return cls(
            name=str(data.get("name") or data.get("case") or ""),
            rover=str(data.get("rover") or ""),
            world=str(data.get("world") or ""),
            lighting=str(data.get("lighting") or ""),
            pose={str(k): float(v) for k, v in raw_pose.items()},
            quad_alt_setpoint_track=float(data.get("quad_alt_setpoint_track")),
            quad_alt_setpoint_coast=float(data.get("quad_alt_setpoint_coast")),
            goals=tuple(_normalize_goal(g) for g in (data.get("goals") or ())),
        )

    def to_h5_attr(self) -> str:
        """Serialize to JSON string for HDF5 root attributes."""
        return json.dumps(self.to_json())

    @classmethod
    def from_h5_attr(cls, raw: str) -> Scenario:
        """Deserialize from HDF5 root attributes."""
        if not raw:
            return cls()
        return cls.from_json(json.loads(raw))

    def labels(self) -> tuple[str, ...]:
        """Non-empty values, in field order, for the tag symlinks."""
        return tuple(part for part in (self.name, self.rover, self.world, self.lighting) if part)

    @staticmethod
    def guidance_goals(
        shape: str,
        size_label: str,
        speed_label: str,
        pose: dict[str, float] | None = None,
        seed: int = 0,
    ) -> tuple[dict[str, Any], ...]:
        """Build the (follow, drive_path) goal tuple with a feasible [x, y, v] trajectory."""
        size_m = SWEEP_SIZES[size_label]
        speed_mps = SWEEP_SPEEDS[speed_label]

        origin_n = float((pose or {}).get("n", 0.0))
        origin_e = float((pose or {}).get("e", 0.0))
        pts = points_from_shape(shape, size_m, seed)
        trajectory = [[origin_n + x, origin_e + y, speed_mps] for x, y in pts]

        return (
            {"name": "follow", "timestamp": 0.0, "content": {}},
            {
                "name": "drive_path",
                "timestamp": 0.0,
                "content": {"trajectory": trajectory},
            },
        )

    @classmethod
    def sweep_walr(
        cls,
        rovers: list[str],
        worlds: list[str],
        lighting: list[str],
        alt_setpoints: list[tuple[float, float]] | None = None,
        goals: tuple[dict[str, Any], ...] = (),
    ) -> Iterator[Scenario]:
        """Generate worlds, then altitude pairs, then lighting, then rovers.

        ``name`` stays ``track`` so the hard-coded runner can execute each case.
        """
        alt_setpoints = alt_setpoints or [(20.0, 20.0)]
        for world in worlds:
            for track_alt, coast_alt in alt_setpoints:
                for light in lighting:
                    for rover in rovers:
                        yield cls(
                            name="track",
                            rover=rover,
                            world=world,
                            lighting=light,
                            quad_alt_setpoint_track=track_alt,
                            quad_alt_setpoint_coast=coast_alt,
                            goals=goals,
                        )
