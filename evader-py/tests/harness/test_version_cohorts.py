"""Two-version P2->P4 cohort isolation and faithful model-parameter sensitivity tests."""

from __future__ import annotations

import json
import subprocess
import sys
from dataclasses import replace
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from evader_py.estimation.car_dynamics import KINEMATIC, RK2, Model, Parameters, car_descriptor
from evader_py.estimation.defaults import SIM_LED_LAYOUT_BODY, bore_camera, example_parameters
from evader_py.estimation.ekf import PROCESS_NOISE_STD
from evader_py.geom.pinhole_frames import CameraGeometry
from evader_py.host.analyze.bag_analyze_cli import build_descriptors_from_replay
from evader_py.host.analyze.replay_folder_writer import write_replay_folder
from evader_py.host.manifest import build_run_manifest


def _run(cmd: list[str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(cmd, check=False, capture_output=True, text=True)


def _make_synthetic_series(
    n_steps: int = 15, dt_s: float = 0.05
) -> dict[str, list[dict[str, Any]]]:
    """Generate a turning-and-accelerating ground truth sequence under a nadir camera."""
    model = Model(example_parameters(), dt_s, KINEMATIC, RK2)
    cmd = (0.35, 0.45)
    st = model.initial(preload=cmd, X=0.0, Y=0.0, phi=0.0, v=1.0)
    cam_pos = [0.0, 0.0, 12.0]
    cam_rot = bore_camera().rotation_body_from_optical.reshape(9).tolist()

    inputs: list[dict[str, Any]] = []
    observations: list[dict[str, Any]] = []
    estimates: list[dict[str, Any]] = []
    truth: list[dict[str, Any]] = []

    for k in range(n_steps):
        t = round(k * dt_s, 6)
        inputs.append(
            {
                "t": t,
                "command": [cmd[0], cmd[1]],
                "camera_position_m": cam_pos,
                "camera_rotation_3x3": cam_rot,
            }
        )
        # Drop observations on odd steps so the EKF prediction step (car model) drives the trajectory.
        observations.append(
            {"t": t, "centroids": [], "led_ids": [0, 1, 2, 3] if k % 3 == 0 else []}
        )
        pose = [float(st.get("X")), float(st.get("Y")), float(st.get("phi"))]
        truth.append({"t": t, "names": ["X", "Y", "phi"], "state": pose})
        estimates.append(
            {
                "t": t,
                "names": ["X", "Y", "phi", "v"],
                "mean": [*pose, float(st.get("v"))],
                "covariance": np.diag([0.05**2, 0.05**2, 0.02**2, 0.5**2]).reshape(16).tolist(),
            }
        )
        st = model.step(st, cmd)

    return {
        "inputs": inputs,
        "observations": observations,
        "estimates": estimates,
        "truth": truth,
    }


def _write_structured_replay(
    dest: Path,
    run_id: str,
    series: dict[str, list[dict[str, Any]]],
    *,
    car_params: Parameters,
    camera: CameraGeometry | None = None,
    centroid_std_px: float = 0.25,
) -> Path:
    params = {
        "process_dt_s": 0.05,
        "beacon_height_m": 0.13,
        "gate_px": 25.0,
        "initial_std": [0.01, 0.01, 0.01, 0.05],
        "lost_after_s": 5.0,
        "cam_sigma_px": centroid_std_px,
        "process_noise_std": PROCESS_NOISE_STD,
        "steer_channel": 1,
        "throttle_channel": 3,
        "steer_rc": [1100, 1500, 1900, 30],
        "throttle_rc": [1100, 1500, 1900, 30],
        "steering_reversed_when_reversing": True,
        "led_positions_body_m": SIM_LED_LAYOUT_BODY.tolist(),
    }
    cam = bore_camera() if camera is None else camera
    descs = build_descriptors_from_replay(params, camera=cam)
    descs["car"] = car_descriptor(car_params, dt_s=0.05)

    env_sw = {
        "env": {"world_file": "air_ground.sdf"},
        "sw": {"git_commit": "deadbeef", "git_dirty": False},
    }
    manifest = build_run_manifest(run_id, descs, env_sw=env_sw)
    write_replay_folder(
        dest,
        source={"stamp": run_id},
        params=params,
        series=series,
        noise={"centroid_std_px": centroid_std_px, "n_residuals": 10},
        metrics={"n_steps": len(series["inputs"]), "n_updates": 5},
        manifest=manifest,
        descriptors=descs,
        model_stats={
            "detector": {
                "name": "detector",
                "base": descs["detector"]["base"],
                "params": descs["detector"]["params"],
                "noise": descs["detector"]["noise"],
                "metrics": {"centroid_residual_std_px": centroid_std_px},
            }
        },
        mission_stats={"run_id": run_id, "scenario": {}, "metrics": {"position_rmse_m": 0.1}},
    )
    return dest


@pytest.mark.p4
def test_two_version_cohort_isolation_and_car_param_sensitivity(tmp_path: Path) -> None:
    """P2->P4 isolates version_key cohorts and reflects recorded car.json parameter changes."""
    series = _make_synthetic_series()
    car_a = example_parameters()
    # Dramatically altered steer_gain & motor_gain so any code ignoring models/car.json fails.
    car_b = replace(car_a, motor_gain=car_a.motor_gain * 4.0, steer_gain=car_a.steer_gain * 3.0)

    run_a = _write_structured_replay(tmp_path / "runs" / "run_a", "run_a", series, car_params=car_a)
    run_b = _write_structured_replay(tmp_path / "runs" / "run_b", "run_b", series, car_params=car_b)

    vk_a = json.loads((run_a / "manifest.json").read_text())["version_key"]
    vk_b = json.loads((run_b / "manifest.json").read_text())["version_key"]
    assert vk_a != vk_b

    pool_out = tmp_path / "pool"
    versions_out = tmp_path / "versions"
    r_pool = _run(
        [
            sys.executable,
            "-m",
            "evader_py.host.pool",
            str(run_a),
            str(run_b),
            "--out",
            str(pool_out),
            "--versions-out",
            str(versions_out),
        ]
    )
    assert r_pool.returncode == 0, r_pool.stderr
    # Multi-version pool must not emit a mixed flat distributions.json.
    assert not (pool_out / "distributions.json").exists()
    cohorts = json.loads((pool_out / "cohorts.json").read_text())["cohorts"]
    assert set(cohorts) == {vk_a, vk_b}
    assert cohorts[vk_a]["runs"] == ["run_a"]
    assert cohorts[vk_b]["runs"] == ["run_b"]

    mc_out = tmp_path / "mc"
    r_sim = _run(
        [
            sys.executable,
            "-m",
            "evader_py.host.simulate",
            str(run_a),
            str(run_b),
            "--pool",
            str(pool_out),
            "--draws",
            "1",
            "--seed",
            "0",
            "--jobs",
            "1",
            "--out",
            str(mc_out),
        ]
    )
    assert r_sim.returncode == 0, r_sim.stderr
    mc_cohorts = json.loads((mc_out / "cohorts.json").read_text())["cohorts"]
    assert set(mc_cohorts) == {vk_a, vk_b}
    # Zero legacy assumptions on structured replays.
    assert mc_cohorts[vk_a]["legacy_assumptions"] == {"run_a": []}
    assert mc_cohorts[vk_b]["legacy_assumptions"] == {"run_b": []}

    grade_out = tmp_path / "grade"
    r_grade = _run(
        [
            sys.executable,
            "-m",
            "evader_py.host.grade",
            str(run_a),
            str(run_b),
            "--mc",
            str(mc_out),
            "--out",
            str(grade_out),
        ]
    )
    assert r_grade.returncode == 0, r_grade.stderr
    assert not (grade_out / "verdict.json").exists()
    verdict_a = json.loads((grade_out / vk_a / "verdict.json").read_text())
    verdict_b = json.loads((grade_out / vk_b / "verdict.json").read_text())
    assert verdict_a["replays"] == ["run_a"]
    assert verdict_b["replays"] == ["run_b"]

    # Faithful replay check: car_b's mismatched dynamics must yield a measurably worse RMSE than car_a.
    rmse_a = verdict_a["scored_draws"][0]["mean_position_rmse_m"]
    rmse_b = verdict_b["scored_draws"][0]["mean_position_rmse_m"]
    assert rmse_b > rmse_a + 0.01, (
        f"expected car.json change to affect replay: {rmse_a} vs {rmse_b}"
    )

    # Also verify camera.json distortion is honored by simulate (not discarded via bore_camera()).
    cam_dist = replace(bore_camera(), dist=np.array([-0.35, 0.12, 0.0, 0.0, 0.0]))
    run_cam = _write_structured_replay(
        tmp_path / "runs" / "run_cam", "run_cam", series, car_params=car_a, camera=cam_dist
    )
    pool_cam = tmp_path / "pool_cam"
    mc_cam = tmp_path / "mc_cam"
    assert (
        _run(
            [sys.executable, "-m", "evader_py.host.pool", str(run_cam), "--out", str(pool_cam)]
        ).returncode
        == 0
    )
    assert (
        _run(
            [
                sys.executable,
                "-m",
                "evader_py.host.simulate",
                str(run_cam),
                "--pool",
                str(pool_cam),
                "--draws",
                "1",
                "--seed",
                "0",
                "--jobs",
                "1",
                "--out",
                str(mc_cam),
            ]
        ).returncode
        == 0
    )
    est_a = (mc_out / vk_a / "draw_00" / "run_a" / "estimates.jsonl").read_text()
    est_cam = (mc_cam / "draw_00" / "run_cam" / "estimates.jsonl").read_text()
    assert est_cam != est_a, "expected camera.json distortion to affect simulated estimates"

    # Refusing cross-version mix against a single flat distributions.json.
    flat_pool = tmp_path / "flat_pool"
    flat_pool.mkdir()
    (flat_pool / "distributions.json").write_text(
        (versions_out / vk_a / "distributions.json").read_text()
    )
    r_bad = _run(
        [
            sys.executable,
            "-m",
            "evader_py.host.simulate",
            str(run_a),
            str(run_b),
            "--pool",
            str(flat_pool),
            "--draws",
            "1",
            "--out",
            str(tmp_path / "mc_bad"),
        ]
    )
    assert r_bad.returncode != 0
