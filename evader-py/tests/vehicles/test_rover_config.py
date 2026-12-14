"""The rover model the companion nodes resolve, and the record they publish into every bag."""

from __future__ import annotations

import json

import numpy as np
import pytest

from evader_py.estimation.car_dynamics import car_from_descriptor
from evader_py.estimation.defaults import (
    DEFAULT_ROVER_MODEL,
    HEAVY_LED_LAYOUT_BODY,
    HEAVY_ROVER_MODEL,
    SIM_LED_LAYOUT_BODY,
    ExampleParameters,
    HeavyParameters,
)
from evader_py.estimation.rover_config import (
    FROM_PARAMETER,
    FROM_REGISTRY,
    encode_record,
    resolve_rover,
    resolved_config_record,
)


def test_heavy_model_resolves_heavy_layout_height_and_rover() -> None:
    """Naming the heavy rover gives its layout, beacon height and rover, not the nominal ones."""
    rover = resolve_rover(HEAVY_ROVER_MODEL)
    assert rover.model == HEAVY_ROVER_MODEL
    np.testing.assert_array_equal(rover.led_layout_body, HEAVY_LED_LAYOUT_BODY)
    assert rover.beacon_height_m == pytest.approx(0.14)
    assert rover.parameters.mass == pytest.approx(HeavyParameters().mass)
    assert rover.parameters.mass > ExampleParameters().mass
    assert rover.layout_source == FROM_REGISTRY
    assert rover.beacon_height_source == FROM_REGISTRY


def test_nominal_model_resolves_nominal_values() -> None:
    """The nominal rover keeps the layout and 0.13 m beacon height the sim config used to set."""
    rover = resolve_rover(DEFAULT_ROVER_MODEL)
    np.testing.assert_array_equal(rover.led_layout_body, SIM_LED_LAYOUT_BODY)
    assert rover.beacon_height_m == pytest.approx(0.13)
    assert rover.parameters.mass == pytest.approx(ExampleParameters().mass)


@pytest.mark.parametrize("model", [None, "", "  "])
def test_missing_model_refuses(model: str | None) -> None:
    """No rover_model means no rover numbers: the node must not fall back to a sim rover."""
    with pytest.raises(ValueError, match="rover_model is not set"):
        resolve_rover(model)


def test_unknown_model_refuses() -> None:
    """A name outside the registry is an error, not the nominal rover."""
    with pytest.raises(ValueError, match="unknown rover model"):
        resolve_rover("no_such_rover")


def test_explicit_parameters_replace_registry_values() -> None:
    """A set led_layout_m or beacon_height_m wins, and the sources say so."""
    layout = (SIM_LED_LAYOUT_BODY * 2.0).reshape(-1).tolist()
    rover = resolve_rover(DEFAULT_ROVER_MODEL, led_layout_m=layout, beacon_height_m=0.2)
    np.testing.assert_allclose(rover.led_layout_body, SIM_LED_LAYOUT_BODY * 2.0)
    assert rover.beacon_height_m == pytest.approx(0.2)
    assert rover.layout_source == FROM_PARAMETER
    assert rover.beacon_height_source == FROM_PARAMETER


def test_empty_layout_parameter_keeps_registry_layout() -> None:
    """An unset ROS double array arrives as None or empty; both mean the registry layout."""
    for empty in (None, []):
        rover = resolve_rover(HEAVY_ROVER_MODEL, led_layout_m=empty)
        np.testing.assert_array_equal(rover.led_layout_body, HEAVY_LED_LAYOUT_BODY)


def test_layout_parameter_must_be_whole_points() -> None:
    """A flattened layout that is not x, y, z per LED is refused."""
    with pytest.raises(ValueError, match="x, y, z per LED"):
        resolve_rover(DEFAULT_ROVER_MODEL, led_layout_m=[0.0, 0.1])


def test_record_round_trips_the_rover_and_layout() -> None:
    """The estimator's record carries a rover descriptor that rebuilds the same coefficients."""
    rover = resolve_rover(HEAVY_ROVER_MODEL)
    record = json.loads(
        encode_record(resolved_config_record(rover, node="/ugv/ugv_estimator", process_dt_s=0.05))
    )
    assert record["rover_model"] == HEAVY_ROVER_MODEL
    np.testing.assert_allclose(record["led_layout_body_m"], HEAVY_LED_LAYOUT_BODY)
    assert record["beacon_height_m"] == pytest.approx(0.14)
    params, dt_s = car_from_descriptor(record["car"])
    assert dt_s == pytest.approx(0.05)
    assert params.mass == pytest.approx(HeavyParameters().mass)
    assert params.lf == pytest.approx(HeavyParameters().lf)


def test_detector_record_has_no_rover() -> None:
    """Without a process step (the detector) the record carries layout and height only."""
    record = resolved_config_record(resolve_rover(DEFAULT_ROVER_MODEL), node="/uav/beacon_detector")
    assert "car" not in record
    assert record["sources"] == {
        "led_layout_body_m": FROM_REGISTRY,
        "beacon_height_m": FROM_REGISTRY,
    }
