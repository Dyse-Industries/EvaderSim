"""The quad URDF (evader_description) against its xacro and the mounts file.

The companion publishes this URDF on /uav/robot_description, and its camera frames replace
config/mounts/sim.yaml on TF. Gazebo spawns this URDF directly.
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
SIM_YAML = ROOT / "ros" / "src" / "evader_companion" / "config" / "sim.yaml"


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


def test_estimator_process_dt_equals_bore_ir_period() -> None:
    """/ugv/ugv_estimator process_dt_s in config/sim.yaml equals 1 / update_rate of downcam."""
    sim_cfg = yaml.safe_load(_need(SIM_YAML).read_text())
    process_dt_s = float(sim_cfg["/ugv/ugv_estimator"]["ros__parameters"]["process_dt_s"])
    sensor = _robot().find("gazebo/sensor[@name='downcam']")
    assert sensor is not None
    rate_el = sensor.find("update_rate")
    assert rate_el is not None and rate_el.text is not None
    assert process_dt_s == pytest.approx(1.0 / float(rate_el.text), abs=1e-9)
