"""Scenario definition that identifies and configures one orchestrated run."""

from __future__ import annotations

import json
from collections.abc import Iterator, Sequence
from dataclasses import asdict, dataclass, field
from itertools import product
from typing import Any

from evader_py.goals import SWEEP_SHAPES, SWEEP_SIZES, SWEEP_SPEEDS, GoalBuilder

LIGHTING_PRESETS = ("cave", "normal", "ultra-bright")
SWEEP_ROVER_MODELS = ("evadersim_rover", "evadersim_rover_heavy")
SWEEP_WORLDS = ("air_ground", "offroad_drive")


def _normalize_goal(item: Any) -> dict[str, Any]:
    if isinstance(item, dict):
        return {
            "name": str(item.get("name") or ""),
            "timestamp": float(item.get("timestamp") or 0.0),
            "content": dict(item.get("content") or {}),
        }
    return {"name": str(item), "timestamp": 0.0, "content": {}}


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
        raw_world = str(data.get("world") or data.get("world_name") or data.get("world_file") or "")
        if "/" in raw_world or raw_world.endswith(".sdf"):
            from pathlib import Path

            raw_world = Path(raw_world).stem
        raw_track = data.get("quad_alt_setpoint_track")
        if raw_track in (None, ""):
            raw_track = data.get("quad_alt_m")
        raw_coast = data.get("quad_alt_setpoint_coast")
        raw_goals = data.get("goals")
        if raw_goals is None and "steps" in data:
            raw_goals = [
                {"name": s.get("kind", ""), "timestamp": 0.0, "content": s.get("params") or {}}
                for s in (data.get("steps") or ())
                if isinstance(s, dict)
            ]
        return cls(
            name=str(data.get("name") or data.get("case") or ""),
            rover=str(data.get("rover") or data.get("rover_model") or ""),
            world=raw_world,
            lighting=str(data.get("lighting") or ""),
            pose={str(k): float(v) for k, v in raw_pose.items()},
            quad_alt_setpoint_track=float(raw_track or 0.0),
            quad_alt_setpoint_coast=float(raw_coast or 0.0),
            goals=tuple(_normalize_goal(g) for g in (raw_goals or ())),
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

    def case_name(self) -> str:
        """Build a descriptive case identifier from rover, world, lighting, alt, and goals."""
        parts = [p for p in (self.rover, self.world, self.lighting) if p]
        track = self.quad_alt_setpoint_track
        coast = self.quad_alt_setpoint_coast
        if track and coast and coast != track:
            parts.append(f"alt{track:g}c{coast:g}")
        elif track:
            parts.append(f"alt{track:g}")
        elif coast:
            parts.append(f"coast{coast:g}")
        for g in self.goals:
            name = g.get("name", "")
            content = g.get("content") or {}
            if "shape" in content:
                parts.append(
                    f"{content['shape']}_{content.get('size_label', '')}_{content.get('speed_label', '')}".strip(
                        "_"
                    )
                )
            elif name:
                parts.append(name)
        return "__".join(parts) or self.name

    @classmethod
    def sweep_walr(
        cls,
        rovers: list[str],
        worlds: list[str],
        lighting: list[str],
        alt_setpoints: list[tuple[float, float]] | None = None,
        shapes: Sequence[str] | None = None,
        sizes: Sequence[str] | None = None,
        speeds: Sequence[str] | None = None,
        seeds: int = 1,
    ) -> Iterator[Scenario]:
        """Worlds, altitude pairs, lighting, rovers, then closed paths.

        Each case is ``track``, spawned at the sweep pose, with that path's goals.
        """
        alt_setpoints = alt_setpoints or [(20.0, 20.0)]
        pose = {"n": 3.0, "e": 0.0, "yaw_deg": 0.0}
        path_shapes = SWEEP_SHAPES if shapes is None else tuple(shapes)
        path_sizes = tuple(SWEEP_SIZES) if sizes is None else tuple(sizes)
        path_speeds = tuple(SWEEP_SPEEDS) if speeds is None else tuple(speeds)
        for world in worlds:
            for track_alt, coast_alt in alt_setpoints:
                for light in lighting:
                    for rover in rovers:
                        for shape, size, speed, seed in product(
                            path_shapes, path_sizes, path_speeds, range(seeds)
                        ):
                            yield cls(
                                name="track",
                                rover=rover,
                                world=world,
                                lighting=light,
                                pose=pose,
                                quad_alt_setpoint_track=track_alt,
                                quad_alt_setpoint_coast=coast_alt,
                                goals=GoalBuilder.guidance(
                                    shape, size, speed, pose=pose, seed=seed
                                ),
                            )
