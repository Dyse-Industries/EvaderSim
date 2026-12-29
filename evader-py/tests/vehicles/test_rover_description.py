"""The vehicle URDFs (evader_py/assets) against their xacro sources and JSON model loader."""

from __future__ import annotations

import json
import shutil
import subprocess

import numpy as np
import pytest

from evader_py.estimation.description import (
    ASSETS_ROOT,
    DEFAULT_QUAD_MODEL,
    DEFAULT_ROVER_MODEL,
    HEAVY_ROVER_MODEL,
    PARAMS_DIR,
    load_vehicle_models,
    model_urdf_text,
    rover_geometry_from_urdf,
)


@pytest.mark.parametrize("model", (DEFAULT_ROVER_MODEL, HEAVY_ROVER_MODEL, DEFAULT_QUAD_MODEL))
def test_model_urdf_is_the_xacro_output(model: str) -> None:
    """Each checked-in model.urdf is exactly what `xacro urdf/<model>.urdf.xacro` writes."""
    text = model_urdf_text(model)
    xacro = shutil.which("xacro")
    if xacro is None:
        pytest.skip("xacro is not installed")
    out = subprocess.run(
        [xacro, f"urdf/{model}.urdf.xacro"],
        cwd=ASSETS_ROOT,
        capture_output=True,
        text=True,
        check=True,
    ).stdout
    assert out == text


@pytest.mark.parametrize(
    ("robot", "asset"),
    [(DEFAULT_ROVER_MODEL, "rover.json"), (HEAVY_ROVER_MODEL, "rover_heavy.json")],
)
def test_load_vehicle_models_merges_urdf_geometry(robot: str, asset: str) -> None:
    """Loaded rover and beacon JSON reflect the parameter file with URDF geometry applied."""
    urdf, _, values = load_vehicle_models(robot)
    rover = json.loads(values["rover"])
    expected = json.loads((PARAMS_DIR / asset).read_text(encoding="utf-8"))
    layout, height = rover_geometry_from_urdf(urdf)
    assert rover["chassis"].pop("beacon_height_m") == pytest.approx(height, abs=1e-12)
    expected["chassis"].pop("beacon_height_m")
    assert rover == expected
    np.testing.assert_allclose(json.loads(values["beacon"])["leds_beacon_m"], layout, atol=1e-9)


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
