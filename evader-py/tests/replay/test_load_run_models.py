"""Tests for loading RoverParams from RunMeta.models in evader_plotlib.load_run."""

from __future__ import annotations

import json
from datetime import UTC, datetime
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("matplotlib", exc_type=ImportError)

from evader_py.replay import ReplayStore, RunMeta
from evader_py.replay import evader_plotlib as eplt
from evader_py.scenario import Scenario


def _write_run(tmp_path: Path, models: dict) -> Path:
    store = ReplayStore(tmp_path / "replay")
    meta = RunMeta(
        name="test_run",
        recorded_at=datetime.now(UTC),
        time_source="sim",
        tags=Scenario(name="test", rover="evadersim_rover"),
        models=models,
    )
    return store.write(
        tmp_path / "replay" / "runs" / "abc123.h5", {"ugv_odom": np.zeros((2, 10))}, meta
    )


def test_load_run_prefers_estimator_dict_rover_params(tmp_path: Path) -> None:
    """Prefer structured estimator rover params over description JSON strings."""
    h5 = _write_run(
        tmp_path,
        {
            "/ugv/description": [
                [1.0, {"rover": json.dumps({"top_speed_mps": 3.0, "wheelbase_m": 0.35})}]
            ],
            "/ugv/ugv_estimator": [
                [
                    2.0,
                    {
                        "rover": {
                            "top_speed_mps": 4.255,
                            "wheelbase_m": 0.328,
                            "max_steer_rad": 0.1801,
                        }
                    },
                ]
            ],
        },
    )
    run = eplt.load_run(tmp_path / "replay", runs_root=tmp_path / "runs", h5_path=h5)
    assert run.rover_params.top_speed_mps == 4.255
    assert run.rover_params.wheelbase_m == 0.328
    assert run.rover_params.max_steer_rad == 0.1801


def test_load_run_parses_description_json_string(tmp_path: Path) -> None:
    """Parse rover params serialized as a JSON string in description metadata."""
    h5 = _write_run(
        tmp_path,
        {
            "/ugv/description": [
                [1.0, {"rover": json.dumps({"top_speed_mps": 3.9, "speed_time_constant_s": 0.4})}]
            ]
        },
    )
    run = eplt.load_run(tmp_path / "replay", runs_root=tmp_path / "runs", h5_path=h5)
    assert run.rover_params.top_speed_mps == 3.9
    assert run.rover_params.speed_time_constant_s == 0.4


def test_load_run_falls_back_when_no_rover_model_in_meta(tmp_path: Path) -> None:
    """Fall back to default rover params when run metadata omits a rover model."""
    h5 = _write_run(tmp_path, {})
    run = eplt.load_run(tmp_path / "replay", runs_root=tmp_path / "runs", h5_path=h5)
    assert run.rover_params.wheelbase_m > 0.0
