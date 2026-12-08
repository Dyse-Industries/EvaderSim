"""The rover URDFs (evader_description) against the rover registry and their xacro source.

At runtime the companion reads the LED layout and beacon height from the URDF, the same
file Gazebo spawns and robot_state_publisher publishes. Offline tools read the registry.
These tests keep the two equal, and keep each checked-in model.urdf equal to what its
xacro source generates, so a change made in one place fails here.
"""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

from evader_py.estimation.defaults import DEFAULT_ROVER_MODEL, HEAVY_ROVER_MODEL, rover_platform
from evader_py.estimation.rover_config import (
    FROM_DESCRIPTION,
    FROM_PARAMETER,
    description_relpath,
    resolve_rover,
    resolved_config_record,
    rover_geometry_from_urdf,
)

PACKAGE = Path(__file__).resolve().parents[2] / "ros" / "src" / "evader_description"
MODELS = (DEFAULT_ROVER_MODEL, HEAVY_ROVER_MODEL)


def _urdf(model: str) -> str:
    path = PACKAGE / description_relpath(model)
    if not path.is_file():
        pytest.skip(f"rover URDF not in this tree ({path})")
    return path.read_text()


@pytest.mark.parametrize("model", MODELS)
def test_registry_matches_urdf(model: str) -> None:
    """The registry's LED layout (by LED index) and beacon height equal the URDF's."""
    layout, height = rover_geometry_from_urdf(_urdf(model))
    platform = rover_platform(model)
    np.testing.assert_allclose(layout, platform.led_layout_body, atol=1e-9)
    assert height == pytest.approx(platform.beacon_height_m, abs=1e-12)


@pytest.mark.parametrize("model", MODELS)
def test_model_urdf_is_the_xacro_output(model: str) -> None:
    """Each checked-in model.urdf is exactly what `xacro urdf/<model>.urdf.xacro` writes."""
    text = _urdf(model)
    xacro = shutil.which("xacro")
    if xacro is None:
        pytest.skip("xacro is not installed")
    out = subprocess.run(
        [xacro, f"urdf/{model}.urdf.xacro"], cwd=PACKAGE, capture_output=True, text=True, check=True
    ).stdout
    assert out == text, (
        f"regenerate: cd {PACKAGE} && xacro urdf/{model}.urdf.xacro > {description_relpath(model)}"
    )


@pytest.mark.parametrize("model", MODELS)
def test_urdf_is_the_runtime_source(model: str) -> None:
    """With a URDF the nodes resolve geometry from it and record which file it was."""
    rover = resolve_rover(model, description=_urdf(model))
    assert rover.layout_source == FROM_DESCRIPTION
    assert rover.beacon_height_source == FROM_DESCRIPTION
    record = resolved_config_record(rover, node="/ugv/ugv_estimator", process_dt_s=1 / 30)
    assert len(record["description_sha256"]) == 64
    assert record["sources"]["led_layout_body_m"] == FROM_DESCRIPTION


def test_parameter_still_replaces_urdf() -> None:
    """An explicit node parameter wins over the URDF, and the record says so."""
    rover = resolve_rover(
        DEFAULT_ROVER_MODEL, description=_urdf(DEFAULT_ROVER_MODEL), beacon_height_m=0.2
    )
    assert rover.beacon_height_m == pytest.approx(0.2)
    assert rover.beacon_height_source == FROM_PARAMETER
    assert rover.layout_source == FROM_DESCRIPTION


def _joint(child: str, xyz: str, *, parent: str = "base_link", kind: str = "fixed") -> str:
    return (
        f'<joint name="{child}_joint" type="{kind}"><parent link="{parent}"/>'
        f'<child link="{child}"/><origin xyz="{xyz}" rpy="0 0 0"/></joint>'
    )


def _robot(*joints: str) -> str:
    return '<robot name="r"><link name="base_link"/>' + "".join(joints) + "</robot>"


def test_parser_orders_leds_by_index() -> None:
    """LED index comes from the link name, not from the order in the file."""
    text = _robot(
        _joint("led_2", "-0.1 0 0.12"),
        _joint("base_footprint", "0 0 -0.13"),
        _joint("led_0", "0.1 0 0.12"),
        _joint("led_1", "0 0.1 0.12"),
        _joint("front_left_steer", "0.16 0.125 -0.045", kind="revolute"),
    )
    layout, height = rover_geometry_from_urdf(text)
    np.testing.assert_allclose(layout, [[0.1, 0, 0.12], [0, 0.1, 0.12], [-0.1, 0, 0.12]])
    assert height == pytest.approx(0.13)


@pytest.mark.parametrize(
    ("joints", "match"),
    [
        (
            (_joint("led_0", "0 0 0"), _joint("led_1", "0 0 0"), _joint("led_2", "0 0 0")),
            "base_footprint",
        ),
        ((_joint("base_footprint", "0.05 0 -0.13"),), "straight below"),
        (
            (
                _joint("base_footprint", "0 0 -0.13"),
                _joint("led_0", "0 0 0"),
                _joint("led_2", "0 0 0"),
                _joint("led_3", "0 0 0"),
            ),
            "led_0 .. led",
        ),
        (
            (_joint("base_footprint", "0 0 -0.13"), _joint("led_0", "0 0 0", kind="revolute")),
            "fixed joint",
        ),
    ],
)
def test_parser_refuses_other_shapes(joints: tuple[str, ...], match: str) -> None:
    """A URDF without a ground link, an offset ground, gapped LED indices or moving LEDs is refused."""
    with pytest.raises(ValueError, match=match):
        rover_geometry_from_urdf(_robot(*joints))
