"""Rules the package layout depends on, and copies of sim constants that must agree.

1. No evader_py module imports ROS, Gazebo or the sim test package.
2. Code the companion imports does not import the offline analysis modules
   (the host scenario runner, the simulated quad, NEES/NIS, replay).
3. The LED layout and the bore camera mount in evader_py.scenes match the Gazebo model and the
   launch config. These read truth-side files only to compare constants; nothing reaches the
   system under test at run time.
"""

import ast
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
from conftest import repo_file

from evader_py.scenes import SIM_LED_LAYOUT_BODY, bore_camera

PACKAGE = Path(__file__).resolve().parent.parent / "evader_py"
ANALYSIS = {
    "scenario",
    "quad",
    "consistency",
    "replay",
    "tracking",
    "analyze",
    "analyze_bag",
    "analyze_replay",
    "analyze_out",
}
FORBIDDEN = {"rclpy", "gz", "harness", "eval", "launch", "launch_ros", "sim"}
MODULES = sorted(
    f.name[:-3] for f in PACKAGE.iterdir() if f.name.endswith(".py") and f.name != "__init__.py"
)


def imports(module: str) -> set[str]:
    """Names imported by one evader_py module."""
    tree = ast.parse((PACKAGE / (module + ".py")).read_text())
    out = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            out.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            out.add(node.module)
            if node.module == "evader_py":
                out.update(f"evader_py.{alias.name}" for alias in node.names)
    return out


@pytest.mark.parametrize("module", MODULES)
def test_no_ros_or_harness_imports(module: str) -> None:
    """No evader_py module imports ROS, Gazebo, or the sim test package."""
    bad = {name for name in imports(module) if name.split(".")[0] in FORBIDDEN}
    assert not bad, f"evader_py.{module} imports {sorted(bad)}"


@pytest.mark.parametrize("module", sorted(set(MODULES) - ANALYSIS))
def test_companion_code_does_not_import_analysis(module: str) -> None:
    """Companion code does not import the offline analysis modules."""
    bad = {
        name
        for name in imports(module)
        if name.split(".")[0] == "evader_py" and name.split(".")[-1] in ANALYSIS
    }
    assert not bad, f"evader_py.{module} is companion code and imports {sorted(bad)}"


def test_led_layout_matches_gazebo_car() -> None:
    """SIM_LED_LAYOUT_BODY matches the Gazebo car LED visuals."""
    root = ET.parse(repo_file("sim", "models", "evadersim_car", "model.sdf")).getroot()
    leds = [v for v in root.iter("visual") if v.get("name", "").startswith("led")]
    sdf = np.array([[float(x) for x in v.find("pose").text.split()[:3]] for v in leds])
    assert len(sdf) == len(SIM_LED_LAYOUT_BODY), "LED count differs between model.sdf and scenes.py"
    key = lambda rows: rows[np.lexsort(rows.T[::-1])]  # noqa: E731
    assert np.allclose(key(sdf), key(SIM_LED_LAYOUT_BODY), atol=1e-3), (
        "SIM_LED_LAYOUT_BODY and the model.sdf LED visuals differ; change both together"
    )


def test_bore_mount_matches_launch_config() -> None:
    """The bore mount matches mounts/sim.yaml."""
    text = repo_file("ros", "src", "evadersim_bringup", "config", "mounts", "sim.yaml").read_text()
    block = text[text.index("bore_ir:") :]
    xyz = [float(v) for v in re.search(r"xyz:\s*\[([^\]]*)\]", block).group(1).split(",")]
    x, y, z, w = [
        float(v) for v in re.search(r"quat_xyzw:\s*\[([^\]]*)\]", block).group(1).split(",")
    ]
    rotation = np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )
    bore = bore_camera()
    assert np.allclose(xyz, bore.position_body_m), (
        "bore mount position differs from mounts/sim.yaml"
    )
    assert np.allclose(rotation, bore.rotation_body_from_optical, atol=1e-6), (
        "bore mount rotation differs from mounts/sim.yaml"
    )
