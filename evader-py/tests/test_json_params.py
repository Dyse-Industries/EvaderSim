"""JSON save and load of the parameter dataclasses."""

from __future__ import annotations

from pathlib import Path

import pytest

from evader_py.estimation.rover_ekf import EkfNoiseParams
from evader_py.json_params import JsonParams
from evader_py.perception.model import BeaconParams
from evader_py.terrain import TerramechParams
from evader_py.vehicles.rover import RoverParams


@pytest.mark.parametrize(
    "params",
    [
        RoverParams(),
        TerramechParams(),
        BeaconParams(),
        EkfNoiseParams(),
        EkfNoiseParams(nis_gate=None),
    ],
)
def test_round_trip(params: JsonParams, tmp_path: Path) -> None:
    """to_json/from_json and save/load give back an equal dataclass (tuples restored)."""
    assert type(params).from_json(params.to_json()) == params
    params.save(tmp_path / "p.json")
    assert type(params).load(tmp_path / "p.json") == params
