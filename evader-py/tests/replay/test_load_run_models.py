"""Tests for the vehicle and beacon parameters that run_view.load_run resolves."""

from __future__ import annotations

from datetime import UTC, datetime
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("matplotlib", exc_type=ImportError)

from evader_py.replay import ReplayStore, RunMeta
from evader_py.replay.run_view import load_run
from evader_py.scenario import Scenario
from evader_py.vehicles.terrain_rover import ChassisParams


def _write_run(tmp_path: Path, models: dict) -> Path:
    store = ReplayStore(tmp_path / "replay")
    meta = RunMeta(
        name="test_run",
        recorded_at=datetime.now(UTC),
        time_source="sim",
        tags=Scenario(name="test", rover="rover"),
        models=models,
    )
    return store.write(
        tmp_path / "replay" / "runs" / "abc123.h5", {"ugv_odom": np.zeros((2, 10))}, meta
    )


def test_load_run_uses_last_recorded_models(tmp_path: Path) -> None:
    """Beacon params are the last ones their node recorded."""
    h5 = _write_run(
        tmp_path,
        {
            "/uav/beacon_detector": [
                [1.0, {"beacon": {"led_radius_m": 0.01}}],
                [2.0, {"beacon": {"led_radius_m": 0.02}}],
            ],
        },
    )
    run = load_run(tmp_path / "replay", runs_root=tmp_path / "runs", h5_path=h5)
    assert run.beacon.led_radius_m == 0.02


def test_camera_params_come_from_recorded_camera_info(tmp_path: Path) -> None:
    """Recorded intrinsics win over the nominal bore camera."""
    h5 = _write_run(tmp_path, {})
    run = load_run(tmp_path / "replay", runs_root=tmp_path / "runs", h5_path=h5)
    assert run.camera_params().width_px == 1280
    run.signals["bore_ir_camera_info"] = np.array([640.0, 480.0, 500.0, 501.0, 320.0, 240.0])
    cam = run.camera_params()
    assert (cam.width_px, cam.height_px, cam.fx, cam.fy) == (640, 480, 500.0, 501.0)
    assert (cam.cx, cam.cy) == (320.0, 240.0)


def test_load_run_takes_the_chassis_of_the_tagged_rover(tmp_path: Path) -> None:
    """The chassis is the tagged robot's 35-state file."""
    h5 = _write_run(tmp_path, {})
    run = load_run(tmp_path / "replay", runs_root=tmp_path / "runs", h5_path=h5)
    assert run.chassis.model_dump() == ChassisParams.from_robot("rover").model_dump()
