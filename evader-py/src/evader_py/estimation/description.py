"""Read vehicle geometry, inertial properties, sensors, and model parameters from checked-in URDFs."""

from __future__ import annotations

import functools
import json
import re
import xml.etree.ElementTree as ET
from collections.abc import Iterable
from dataclasses import replace
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from evader_py.geom.pinhole_frames import CameraGeometry, make_camera

ASSETS_ROOT = Path(__file__).resolve().parents[1] / "assets"
MODELS_DIR = ASSETS_ROOT / "models"
URDF_DIR = ASSETS_ROOT / "urdf"
PARAMS_DIR = ASSETS_ROOT / "params"

DEFAULT_ROVER_MODEL = "rover"
HEAVY_ROVER_MODEL = "rover_heavy"
DEFAULT_QUAD_MODEL = "quad"

BEACON_LINK = "base_link"
GROUND_LINK = "base_footprint"
LED_LINK = re.compile(r"led_(\d+)")


def model_urdf_text(model: str) -> str:
    """Return the checked-in ``model.urdf`` text for ``model``."""
    return (MODELS_DIR / model / "model.urdf").read_text(encoding="utf-8")


def model_param_path(robot: str, name: str = "rover") -> Path:
    """Return ``params/<name>.json`` (or per-robot rover file for ``name='rover'``)."""
    stem = robot if name == "rover" else name
    return PARAMS_DIR / f"{stem}.json"


def _fixed_offset(joint: ET.Element) -> np.ndarray:
    """A fixed joint's child position in its parent link; the joint must not rotate it."""
    origin = joint.find("origin")
    xyz = (
        [0.0, 0.0, 0.0]
        if origin is None
        else [float(v) for v in origin.get("xyz", "0 0 0").split()]
    )
    rpy = (
        [0.0, 0.0, 0.0]
        if origin is None
        else [float(v) for v in origin.get("rpy", "0 0 0").split()]
    )
    if any(abs(v) > 1e-12 for v in rpy):
        raise ValueError(f"joint {joint.get('name')} rotates its child; expected a pure offset")
    return np.array(xyz, dtype=np.float64)


def rover_geometry_from_urdf(text: str) -> tuple[np.ndarray, float]:
    """LED layout in ``base_link`` and beacon height from a rover's URDF.

    The LEDs are the links ``led_<i>``, each on a fixed joint from ``base_link``; ``i`` is the
    LED index. ``base_link`` is the beacon frame and ``base_footprint`` (fixed, straight
    below it) is the ground, so the beacon height is the distance between them. Raises
    ``ValueError`` when the URDF does not have that shape.
    """
    root = ET.fromstring(text)
    leds: dict[int, np.ndarray] = {}
    height = None
    for joint in root.findall("joint"):
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            continue
        child_link = child.get("link") or ""
        match = LED_LINK.fullmatch(child_link)
        if not match and child_link != GROUND_LINK:
            continue
        if parent.get("link") != BEACON_LINK or joint.get("type") != "fixed":
            raise ValueError(f"{child_link} must hang on a fixed joint from {BEACON_LINK}")
        offset = _fixed_offset(joint)
        if match:
            leds[int(match.group(1))] = offset
        else:
            if abs(offset[0]) > 1e-12 or abs(offset[1]) > 1e-12 or offset[2] >= 0.0:
                raise ValueError(f"{GROUND_LINK} must be straight below {BEACON_LINK}")
            height = float(-offset[2])
    if height is None:
        raise ValueError(f"URDF has no {GROUND_LINK} under {BEACON_LINK}")
    if sorted(leds) != list(range(len(leds))) or len(leds) < 3:
        raise ValueError(f"LED links must be led_0 .. led_<n-1> with n >= 3; found {sorted(leds)}")
    return np.array([leds[i] for i in range(len(leds))], dtype=np.float64), height


def rover_rigid_body(text: str) -> tuple[float, float, float, float]:
    """base_link mass, base_link izz, lf, lr.

    lf is the shared +x of the two ``*_steer`` joints whose parent is base_link.
    lr is the absolute value of the shared x of ``rear_left_wheel`` and
    ``rear_right_wheel``. Raise if the two joints on an axle disagree.
    """
    root = ET.fromstring(text)
    base = root.find(f"link[@name='{BEACON_LINK}']")
    if base is None:
        raise ValueError(f"URDF has no {BEACON_LINK} link")
    inertial = base.find("inertial")
    if inertial is None:
        raise ValueError(f"{BEACON_LINK} has no inertial element")
    mass_el = inertial.find("mass")
    inertia_el = inertial.find("inertia")
    if mass_el is None or inertia_el is None:
        raise ValueError(f"{BEACON_LINK} inertial missing mass or inertia")
    mass = float(mass_el.attrib["value"])
    izz = float(inertia_el.attrib["izz"])

    front_x: list[float] = []
    rear_x: list[float] = []
    for joint in root.findall("joint"):
        parent = joint.find("parent")
        child = joint.find("child")
        origin = joint.find("origin")
        if parent is None or child is None or origin is None:
            continue
        if parent.get("link") != BEACON_LINK:
            continue
        cname = child.get("link") or ""
        xyz = [float(v) for v in origin.get("xyz", "0 0 0").split()]
        if cname.endswith("_steer"):
            front_x.append(xyz[0])
        elif cname in ("rear_left_wheel", "rear_right_wheel"):
            rear_x.append(xyz[0])

    if len(front_x) != 2 or abs(front_x[0] - front_x[1]) > 1e-12:
        raise ValueError(f"expected two agreeing *_steer joints on {BEACON_LINK}; got {front_x}")
    if len(rear_x) != 2 or abs(rear_x[0] - rear_x[1]) > 1e-12:
        raise ValueError(f"expected two agreeing rear wheel joints on {BEACON_LINK}; got {rear_x}")
    return mass, izz, float(front_x[0]), float(abs(rear_x[0]))


def _control_peak(control: ET.Element) -> float:
    """Largest ``|(s + offset) * multiplier|`` over the normalized servo command s in [0, 1]."""
    multiplier = float(control.findtext("multiplier", "1"))
    offset = float(control.findtext("offset", "0"))
    return abs(multiplier) * max(abs(offset), abs(1.0 + offset))


def _agreeing(values: list[float], what: str) -> float:
    if not values:
        raise ValueError(f"URDF has no {what}")
    if max(values) - min(values) > 1e-12:
        raise ValueError(f"{what} disagree: {values}")
    return values[0]


def rover_drive_limits(text: str) -> tuple[float, float]:
    """Full-command rover speed (m/s) and steer angle (rad) from the ArduPilotPlugin controls.

    A control maps the normalized servo command s in [0, 1] to ``(s + offset) * multiplier``.
    Speed is the peak of the ``VELOCITY`` wheel controls times that wheel's collision
    cylinder radius. Steer is the peak of the ``POSITION`` steering controls, capped at the
    steering joint limit. The torque limit (``cmd_max``) and the autopilot's servo
    scaling are not modeled.
    """
    root = ET.fromstring(text)
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    links = {link.get("name"): link for link in root.findall("link")}
    speeds: list[float] = []
    steers: list[float] = []
    for control in root.iter("control"):
        name = control.findtext("jointName", "")
        kind = control.findtext("type", "")
        joint = joints.get(name)
        if joint is None:
            raise ValueError(f"control names joint {name!r}, which the URDF does not have")
        if kind == "VELOCITY":
            child = joint.find("child")
            link = links.get(child.get("link") if child is not None else None)
            cyl = None if link is None else link.find("collision/geometry/cylinder")
            if cyl is None or "radius" not in cyl.attrib:
                raise ValueError(f"{name} drives a link with no collision cylinder radius")
            speeds.append(_control_peak(control) * float(cyl.attrib["radius"]))
        elif kind == "POSITION":
            limit = joint.find("limit")
            peak = _control_peak(control)
            if limit is not None:
                peak = min(
                    peak, float(limit.get("upper", "inf")), -float(limit.get("lower", "-inf"))
                )
            steers.append(peak)
    return _agreeing(speeds, "wheel VELOCITY controls"), _agreeing(
        steers, "steering POSITION controls"
    )


def led_disk_radius(text: str) -> float:
    """Visual cylinder radius of led_0. Every led_<i> visual must match it."""
    root = ET.fromstring(text)
    radii: dict[str, float] = {}
    for link in root.findall("link"):
        lname = link.get("name") or ""
        if not LED_LINK.fullmatch(lname):
            continue
        cyl = link.find("visual/geometry/cylinder")
        if cyl is None or "radius" not in cyl.attrib:
            raise ValueError(f"{lname} has no visual cylinder radius")
        radii[lname] = float(cyl.attrib["radius"])
    if "led_0" not in radii:
        raise ValueError("URDF has no led_0 visual cylinder")
    r0 = radii["led_0"]
    for lname, r in radii.items():
        if abs(r - r0) > 1e-12:
            raise ValueError(f"{lname} radius {r} disagrees with led_0 radius {r0}")
    return r0


def load_vehicle_models(
    robot: str, models: Iterable[str] | None = None
) -> tuple[str, tuple[str, ...], dict[str, str]]:
    """Load ``robot``'s URDF and serialized JSON models with URDF geometry applied."""
    urdf = model_urdf_text(robot)
    names = (
        tuple(models)
        if models is not None
        else tuple(
            sorted(
                {
                    "rover" if p.stem.startswith("rover_") else p.stem
                    for p in PARAMS_DIR.glob("*.json")
                }
            )
        )
    )
    values: dict[str, str] = {}
    for name in names:
        asset = model_param_path(robot, name)
        if asset.is_file():
            params = json.loads(asset.read_text(encoding="utf-8"))
            if name == "rover":
                params["beacon_height_m"] = rover_geometry_from_urdf(urdf)[1]
            elif name == "beacon":
                params["leds_beacon_m"] = rover_geometry_from_urdf(urdf)[0].tolist()
                params["led_radius_m"] = led_disk_radius(urdf)
            values[name] = json.dumps(params)
        elif name == "rover":
            raise FileNotFoundError(f"no rover model for robot {robot!r}: {asset}")
    return urdf, names, values


def _resolve_optical_link(
    sensor: ET.Element, camera_link: str, by_child: dict[str, ET.Element]
) -> str:
    """Resolve the optical link for a camera sensor from ``*_optical`` or ``gz_frame_id``."""
    optical_link = f"{camera_link}_optical"
    if optical_link in by_child:
        return optical_link
    gz_frame = sensor.find("gz_frame_id")
    if gz_frame is not None and gz_frame.text:
        candidate = gz_frame.text.strip().rsplit("/", 1)[-1]
        if candidate in by_child:
            return candidate
    raise ValueError(f"optical link {optical_link!r} not found in URDF")


def camera_from_urdf(text: str, sensor_name: str, name: str) -> CameraGeometry:
    """width, height, and horizontal_fov from the Gazebo camera sensor.

    position_body_m and rotation_body_from_optical are the *_optical link
    composed into base_link. That composition matches optical_mount of the
    camera-link rpy for the fixed optical joint rpy="-π/2 0 -π/2".
    """
    root = ET.fromstring(text)
    model_name = root.get("name") or "unknown"
    sensor = None
    camera_link = None
    for gz in root.findall("gazebo"):
        s = gz.find(f"sensor[@name='{sensor_name}']")
        if s is not None:
            sensor = s
            camera_link = gz.get("reference")
            break
    if sensor is None or camera_link is None:
        raise ValueError(f"sensor {sensor_name!r} not found in URDF")

    cam = sensor.find("camera")
    if cam is None:
        raise ValueError(f"sensor {sensor_name!r} has no <camera> element")
    hfov_el = cam.find("horizontal_fov")
    img_el = cam.find("image")
    if hfov_el is None or hfov_el.text is None or img_el is None:
        raise ValueError(f"sensor {sensor_name!r} missing horizontal_fov or image")
    width_el = img_el.find("width")
    height_el = img_el.find("height")
    if width_el is None or width_el.text is None or height_el is None or height_el.text is None:
        raise ValueError(f"sensor {sensor_name!r} missing image width or height")

    width = int(width_el.text)
    height = int(height_el.text)
    hfov = float(hfov_el.text)

    by_child: dict[str, ET.Element] = {}
    for joint in root.findall("joint"):
        child = joint.find("child")
        if child is not None and child.get("link"):
            by_child[child.attrib["link"]] = joint

    optical_link = _resolve_optical_link(sensor, camera_link, by_child)

    pos = np.zeros(3, dtype=np.float64)
    rot = np.eye(3, dtype=np.float64)
    link = optical_link
    while link != BEACON_LINK:
        if link not in by_child:
            raise ValueError(f"broken joint chain from {optical_link!r} to {BEACON_LINK}")
        joint = by_child[link]
        origin = joint.find("origin")
        xyz = (
            np.zeros(3, dtype=np.float64)
            if origin is None
            else np.array([float(v) for v in origin.get("xyz", "0 0 0").split()], dtype=np.float64)
        )
        rpy = (
            [0.0, 0.0, 0.0]
            if origin is None
            else [float(v) for v in origin.get("rpy", "0 0 0").split()]
        )
        jrot = Rotation.from_euler("xyz", rpy).as_matrix()  # URDF rpy: Rz(y) @ Ry(p) @ Rx(r)
        pos = xyz + jrot @ pos
        rot = jrot @ rot
        parent = joint.find("parent")
        if parent is None or not parent.get("link"):
            raise ValueError(f"joint for {link!r} missing parent")
        link = parent.attrib["link"]

    source = f"evader-py/src/evader_py/assets/models/{model_name}/model.urdf {sensor_name}"
    return make_camera(name, width, height, hfov, pos, rot, source)


@functools.cache
def _default_bore() -> CameraGeometry:
    return camera_from_urdf(model_urdf_text(DEFAULT_QUAD_MODEL), "downcam", "bore")


def bore_camera(**overrides: Any) -> CameraGeometry:
    """Return ``quad``'s ``downcam`` ``CameraGeometry`` with optional overrides."""
    return replace(_default_bore(), **overrides)
