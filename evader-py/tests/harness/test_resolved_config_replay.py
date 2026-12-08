"""Bag replay takes the car configuration from what the companion ran, not from the run's env."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

from evader_py.estimation.defaults import (
    DEFAULT_ROVER_MODEL,
    HEAVY_LED_LAYOUT_BODY,
    HEAVY_ROVER_MODEL,
    SIM_LED_LAYOUT_BODY,
    heavy_parameters,
)
from evader_py.estimation.rover_config import resolve_rover, resolved_config_record
from evader_py.geom.pinhole_frames import beacon_from_descriptor
from evader_py.host.analyze.bag_analyze_cli import (
    Stop,
    _apply_resolved_config,
    build_descriptors_from_replay,
)
from evader_py.host.analyze.companion_bag_reader import (
    DETECTOR_CONFIG_TOPIC,
    ESTIMATOR_CONFIG_TOPIC,
    read_extract,
)

BASE_PARAMS = {
    "process_dt_s": 0.0333333333,
    "gate_px": 15.0,
    "initial_std": [0.05, 0.05, 0.02, 0.5],
    "lost_after_s": 5.0,
    "steer_channel": 1,
    "throttle_channel": 3,
    "steer_rc": [1100, 1500, 1900, 30],
    "throttle_rc": [1100, 1500, 1900, 30],
    "steering_reversed_when_reversing": True,
}
NOMINAL_ENV = {"env": {"rover_model": DEFAULT_ROVER_MODEL}, "sw": {"git_commit": "x"}}


def _records(model: str) -> dict:
    rover = resolve_rover(model)
    return {
        ESTIMATOR_CONFIG_TOPIC: resolved_config_record(
            rover, node="/ugv/ugv_estimator", process_dt_s=BASE_PARAMS["process_dt_s"]
        ),
        DETECTOR_CONFIG_TOPIC: resolved_config_record(rover, node="/uav/beacon_detector"),
    }


def test_record_wins_over_env_rover_model() -> None:
    """A heavy record in the bag gives heavy descriptors even when the env names the nominal rover."""
    params = dict(BASE_PARAMS)
    assumptions = _apply_resolved_config(
        params, {}, {"resolved_config": _records(HEAVY_ROVER_MODEL)}, NOMINAL_ENV
    )
    assert assumptions == []
    assert params["rover_model"] == HEAVY_ROVER_MODEL
    assert params["beacon_height_m"] == pytest.approx(0.14)
    desc = build_descriptors_from_replay(params)
    height, layout = beacon_from_descriptor(desc["beacon"])
    assert height == pytest.approx(0.14)
    np.testing.assert_allclose(layout, HEAVY_LED_LAYOUT_BODY)
    assert desc["car"]["params"]["mass_kg"] == pytest.approx(heavy_parameters().mass)


def test_overlay_beacon_height_still_wins() -> None:
    """A --params overlay key replaces the record's value."""
    params = dict(BASE_PARAMS, beacon_height_m=0.5)
    _apply_resolved_config(
        params,
        {"beacon_height_m": "yaml"},
        {"resolved_config": _records(HEAVY_ROVER_MODEL)},
        NOMINAL_ENV,
    )
    assert params["beacon_height_m"] == pytest.approx(0.5)


def test_detector_and_estimator_layouts_must_agree() -> None:
    """Two nodes that solved with different layouts stop the analysis."""
    records = _records(DEFAULT_ROVER_MODEL)
    records[DETECTOR_CONFIG_TOPIC] = _records(HEAVY_ROVER_MODEL)[DETECTOR_CONFIG_TOPIC]
    with pytest.raises(Stop, match="different LED layouts"):
        _apply_resolved_config(dict(BASE_PARAMS), {}, {"resolved_config": records}, NOMINAL_ENV)


def test_bag_without_record_falls_back_and_says_so() -> None:
    """An older bag uses the env's registry entry and records that assumption."""
    params = dict(BASE_PARAMS)
    assumptions = _apply_resolved_config(params, {}, {"resolved_config": {}}, NOMINAL_ENV)
    assert assumptions == ["legacy_rover_platform_from_env"]
    assert params["rover_model"] == DEFAULT_ROVER_MODEL
    assert params["led_positions_body_m"] == SIM_LED_LAYOUT_BODY.tolist()


def test_extract_carries_resolved_config(tmp_path: Path) -> None:
    """The jsonl extract format reads the record the same way the bag reader does."""
    record = _records(HEAVY_ROVER_MODEL)[ESTIMATOR_CONFIG_TOPIC]
    path = tmp_path / "extract.jsonl"
    path.write_text(
        json.dumps({"kind": "resolved_config", "topic": ESTIMATOR_CONFIG_TOPIC, "config": record})
        + "\n"
    )
    data = read_extract(path)
    assert data["resolved_config"][ESTIMATOR_CONFIG_TOPIC]["rover_model"] == HEAVY_ROVER_MODEL
    assert ESTIMATOR_CONFIG_TOPIC in data["topics"]
