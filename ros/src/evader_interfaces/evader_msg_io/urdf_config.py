"""ROS-side URDF loading and conversion to pure ``evader_py`` parameter dataclasses."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from evader_py.perception.model import BeaconParams
from evader_py.vehicles.rover import RoverParams

DESCRIPTION_PACKAGE = "evader_description"


def installed_urdf_text(model: str | None) -> str | None:
    """Read ``models/<model>/model.urdf`` from ``evader_description`` share, or None."""
    if not model:
        return None
    try:
        share = Path(get_package_share_directory(DESCRIPTION_PACKAGE))
    except PackageNotFoundError:
        return None
    path = share / "models" / model / "model.urdf"
    return path.read_text(encoding="utf-8") if path.is_file() else None


def _parse_xyz(text: str | None) -> tuple[float, float, float]:
    parts = [float(v) for v in (text or "0 0 0").split()]
    return (parts[0], parts[1], parts[2])


def beacon_params_from_urdf(
    urdf_text: str,
    *,
    led_layout_override: list[float] | None = None,
) -> tuple[BeaconParams, float]:
    """Extract ``(BeaconParams, beacon_height_m)`` from a rover URDF string."""
    root = ET.fromstring(urdf_text)
    beacon_height_m = 0.13
    leds: dict[int, tuple[float, float, float]] = {}
    led_radius_m = 0.035

    for joint in root.findall("joint"):
        child = joint.find("child")
        parent = joint.find("parent")
        origin = joint.find("origin")
        if child is None or origin is None:
            continue
        cname = child.attrib.get("link", "")
        pname = parent.attrib.get("link", "") if parent is not None else ""
        xyz = _parse_xyz(origin.attrib.get("xyz"))
        if pname == "base_footprint" and cname == "base_link":
            beacon_height_m = xyz[2]
        elif cname.startswith("led_"):
            try:
                idx = int(cname.split("_", 1)[1])
            except ValueError:
                continue
            leds[idx] = xyz

    for link in root.findall("link"):
        if link.attrib.get("name", "").startswith("led_"):
            cyl = link.find(".//cylinder")
            if cyl is not None and "radius" in cyl.attrib:
                led_radius_m = float(cyl.attrib["radius"])
                break

    if led_layout_override is not None:
        pts = tuple(
            (
                float(led_layout_override[i]),
                float(led_layout_override[i + 1]),
                float(led_layout_override[i + 2]),
            )
            for i in range(0, len(led_layout_override), 3)
        )
    elif leds:
        pts = tuple(leds[i] for i in sorted(leds))
    else:
        pts = BeaconParams().leds_beacon_m

    return BeaconParams(leds_beacon_m=pts, led_radius_m=led_radius_m), beacon_height_m


def rover_params_from_urdf(urdf_text: str | None = None) -> RoverParams:
    """Build ``RoverParams`` using URDF beacon height when available."""
    base = RoverParams()
    if not urdf_text:
        return base
    _, beacon_height_m = beacon_params_from_urdf(urdf_text)
    return RoverParams(
        wheelbase_m=base.wheelbase_m,
        track_m=base.track_m,
        beacon_height_m=beacon_height_m,
        max_steer_rad=base.max_steer_rad,
        steer_time_constant_s=base.steer_time_constant_s,
        top_speed_mps=base.top_speed_mps,
        speed_time_constant_s=base.speed_time_constant_s,
        reverse=base.reverse,
    )
