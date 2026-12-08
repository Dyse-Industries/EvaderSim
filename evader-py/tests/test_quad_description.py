"""The quad URDF (evader_description) against its xacro, the mounts file and the Gazebo SDF.

The companion publishes this URDF on /uav/robot_description, and its camera frames replace
config/mounts/sim.yaml on TF. Gazebo spawns this URDF; the old SDF quad
(sim/assets/models/iris_downcam) stays as the reference until the URDF quad has flown, and these
tests keep their cameras equal, so a mount changed in one place fails here.
"""

from __future__ import annotations

import math
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
PACKAGE = ROOT / "ros" / "src" / "evader_description"
MODEL = "evadersim_quad"
URDF = PACKAGE / "models" / MODEL / "model.urdf"
MOUNTS = ROOT / "ros" / "src" / "evader_companion" / "config" / "mounts" / "sim.yaml"
SDF = ROOT / "sim" / "assets" / "models" / "iris_downcam" / "model.sdf"
CAMERAS = ("downcam", "borecam_rgb", "fwdcam_rgb", "fwdcam_ir")


def _need(path: Path) -> Path:
    if not path.is_file():
        pytest.skip(f"not in this tree: {path}")
    return path


def _robot() -> ET.Element:
    return ET.parse(_need(URDF)).getroot()


def _rpy(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                              math.cos(y), math.sin(y))  # fmt: skip
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return rz @ ry @ rx


def _quat_xyzw(q: list[float]) -> np.ndarray:
    x, y, z, w = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def _pose_in_base(robot: ET.Element, link: str) -> tuple[np.ndarray, np.ndarray]:
    """Position and rotation of ``link`` in base_link, following the fixed joints up."""
    by_child = {j.find("child").get("link"): j for j in robot.findall("joint")}
    p, r = np.zeros(3), np.eye(3)
    while link != "base_link":
        joint = by_child[link]
        origin = joint.find("origin")
        xyz = np.array([float(v) for v in origin.get("xyz", "0 0 0").split()])
        rot = _rpy(*[float(v) for v in origin.get("rpy", "0 0 0").split()])
        p, r = xyz + rot @ p, rot @ r
        link = joint.find("parent").get("link")
    return p, r


def test_model_urdf_is_the_xacro_output() -> None:
    """The checked-in model.urdf is exactly what `xacro urdf/evadersim_quad.urdf.xacro` writes."""
    text = _need(URDF).read_text()
    xacro = shutil.which("xacro")
    if xacro is None:
        pytest.skip("xacro is not installed")
    out = subprocess.run(
        [xacro, f"urdf/{MODEL}.urdf.xacro"], cwd=PACKAGE, capture_output=True, text=True, check=True
    ).stdout
    assert out == text, f"regenerate: cd {PACKAGE} && xacro urdf/{MODEL}.urdf.xacro > {URDF}"


def test_plugins_name_links_and_joints_that_exist() -> None:
    """Every link and joint the Gazebo systems and the ArduPilot plugin name is in the URDF."""
    robot = _robot()
    links = {link.get("name") for link in robot.findall("link")}
    joints = {joint.get("name") for joint in robot.findall("joint")}
    named = 0
    for plugin in robot.iter("plugin"):
        for tag, pool in (("link_name", links), ("joint_name", joints), ("jointName", joints)):
            for el in plugin.iter(tag):
                assert el.text in pool, (plugin.get("filename"), el.text)
                named += 1
        for el in plugin.iter("imuName"):
            link, sensor = el.text.split("::")
            assert link in links
            assert robot.find(f"gazebo[@reference='{link}']/sensor[@name='{sensor}']") is not None
    assert named == 8 + 4 + 4  # lift-drag per blade, apply-joint-force, motor channels


def test_bore_ir_mount_equals_the_mounts_file() -> None:
    """uav/bore_ir_optical from the URDF is the mount config/mounts/sim.yaml holds."""
    mount = yaml.safe_load(_need(MOUNTS).read_text())["bore_ir"]
    assert mount["child"] == "uav/bore_ir_optical"
    p, r = _pose_in_base(_robot(), "bore_ir_optical")
    np.testing.assert_allclose(p, mount["xyz"], atol=1e-9)
    np.testing.assert_allclose(r, _quat_xyzw(mount["quat_xyzw"]), atol=1e-7)


def _sdf_camera(sdf: ET.Element, name: str) -> dict:
    link = sdf.find(f".//link[@name='{name}_link']")
    sensor = link.find(f"sensor[@name='{name}']")
    noise = sensor.find("camera/noise/stddev")
    return {
        "pose": [float(v) for v in link.find("pose").text.split()],
        "topic": sensor.find("topic").text,
        "always_on": sensor.find("always_on").text,
        "rate": float(sensor.find("update_rate").text),
        "hfov": float(sensor.find("camera/horizontal_fov").text),
        "size": (sensor.find("camera/image/width").text, sensor.find("camera/image/height").text),
        "format": sensor.find("camera/image/format").text,
        "noise": float(noise.text) if noise is not None else 0.0,
    }


@pytest.mark.parametrize("name", CAMERAS)
def test_cameras_equal_the_gazebo_sdf(name: str) -> None:
    """Each URDF camera has the pose and sensor settings of the iris_downcam SDF camera."""
    sdf = _sdf_camera(ET.parse(_need(SDF)).getroot(), name)
    robot = _robot()
    p, r = _pose_in_base(robot, f"{name}_link")
    np.testing.assert_allclose(p, sdf["pose"][:3], atol=1e-9)
    np.testing.assert_allclose(r, _rpy(*sdf["pose"][3:]), atol=1e-6)
    sensor = robot.find(f"gazebo[@reference='{name}_link']/sensor[@name='{name}']")
    noise = sensor.find("camera/noise/stddev")
    urdf = {
        "topic": sensor.find("topic").text,
        "always_on": sensor.find("always_on").text,
        "rate": float(sensor.find("update_rate").text),
        "hfov": float(sensor.find("camera/horizontal_fov").text),
        "size": (sensor.find("camera/image/width").text, sensor.find("camera/image/height").text),
        "format": sensor.find("camera/image/format").text,
        "noise": float(noise.text) if noise is not None else 0.0,
    }
    assert urdf == {k: v for k, v in sdf.items() if k != "pose"}
