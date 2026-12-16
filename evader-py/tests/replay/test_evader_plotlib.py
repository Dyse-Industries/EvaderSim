"""Unit tests for evader_py.replay.evader_plotlib."""

from __future__ import annotations

import json
from datetime import UTC, datetime
from pathlib import Path

import numpy as np
import pytest

from evader_py.replay import ReplayStore, RunMeta, Scenario

matplotlib = pytest.importorskip("matplotlib", exc_type=ImportError)

matplotlib.use("Agg")

import matplotlib.pyplot as plt  # noqa: E402

from evader_py.replay import evader_plotlib as eplt  # noqa: E402


def _stage_synthetic_run(tmp_path: Path) -> tuple[Path, Path]:
    """Write one synthetic HDF5 replay run and matching ``truth.jsonl``."""
    replay_root = tmp_path / "replay"
    runs_root = tmp_path / "runs"
    run_id = "deadbeef12345678"

    t = np.linspace(1.0, 5.0, 41)
    ugv_odom = np.column_stack(
        [
            t,
            0.8 * (t - 1.0),
            0.3 * np.sin(t),
            np.zeros_like(t),
            0.2 * np.cos(t),
            np.full_like(t, 0.8),
            np.full_like(t, 0.04),
            np.full_like(t, 0.005),
            np.full_like(t, 0.06),
            np.full_like(t, 0.01),
        ]
    )
    uav_pose = np.column_stack(
        [
            t,
            0.8 * (t - 1.0),
            0.3 * np.sin(t),
            np.full_like(t, 8.0),
            np.zeros_like(t),
            np.zeros_like(t),
            np.zeros_like(t),
        ]
    )
    signals: dict[str, np.ndarray] = {
        "ugv_odom": ugv_odom,
        "uav_pose": uav_pose,
        "ugv_track": np.array([[1.0, 0.0], [2.0, 1.0], [4.0, 2.0]], dtype=float),
        "uav_flight_phase": np.array([[1.0, 1.0, 4.0], [2.2, 3.0, 6.0]], dtype=float),
        "ugv_drive": np.column_stack([t, np.ones_like(t), 0.1 * np.sin(t), np.full_like(t, 0.5)]),
        "beacon_obs": np.array(
            [
                [2.0, 1.0, 0.0, 0.0, 7.8, 1.0, 0.0, 0.0, 0.0, 4.0, 0.6],
                [3.5, 1.0, 0.1, -0.1, 7.8, 1.0, 0.0, 0.0, 0.0, 4.0, 0.5],
            ],
            dtype=float,
        ),
        "bore_ir_camera_info": np.array([120.0, 80.0, 100.0, 100.0, 60.0, 40.0]),
    }
    scenario = Scenario(
        name="track",
        rover="evadersim_rover_heavy",
        world="air_ground",
        pose={"n": 0.0, "e": 0.0, "yaw_deg": 0.0},
        goals=(
            {
                "name": "drive_path",
                "timestamp": 0.0,
                "content": {"trajectory": [[0.0, 0.0, 1.5], [0.0, 4.0, 1.5]]},
            },
        ),
    )
    meta = RunMeta(
        name="track",
        recorded_at=datetime(2026, 12, 15, 12, 0, tzinfo=UTC),
        time_source="sim",
        tags=scenario,
    )
    ReplayStore(replay_root).write(replay_root / "runs" / f"{run_id}.h5", signals, meta)

    run_dir = runs_root / run_id
    run_dir.mkdir(parents=True)
    rows = [
        json.dumps(
            {
                "sim_time": float(tk),
                "rover": {
                    "n": float(0.3 * np.sin(tk)),
                    "e": float(0.8 * (tk - 1.0)),
                    "d": 0.0,
                    "yaw_ned": 1.57,
                },
                "quad": {
                    "n": float(0.3 * np.sin(tk)),
                    "e": float(0.8 * (tk - 1.0)),
                    "d": -8.0,
                    "yaw_ned": 1.57,
                },
            }
        )
        for tk in t
    ]
    (run_dir / "truth.jsonl").write_text("\n".join(rows), encoding="utf-8")
    return replay_root, runs_root


def test_load_run_and_2d_views(tmp_path: Path) -> None:
    """RunView resolves platform geometry and draws 2D ENU vehicles and ellipses."""
    replay_root, runs_root = _stage_synthetic_run(tmp_path)
    eplt.apply_style()
    run = eplt.load_run(replay_root, runs_root=runs_root, tag="evadersim_rover_heavy")
    assert run.rover_params.wheelbase_m == 0.48
    assert run.rover_params.beacon_height_m == 0.14
    assert run.beacon.points.shape == (4, 3)
    assert run.has_truth
    assert run.waypoints_enu() is not None
    assert len(eplt.led_rgb(0)) == 3

    fig, ax = plt.subplots()
    eplt.enu_axes(ax, title=run.title, waypoints=run.waypoints_enu(), flat_pad=True)
    od = run.signals["ugv_odom"]
    eplt.paint_rovers(
        ax,
        (od[:, 1], od[:, 2], od[:, 4]),
        t=od[:, 0],
        params=run.rover_params,
        color=eplt.PALETTE["ugv_est"],
        label="est",
    )
    eplt.paint_rovers(ax, (od[:, 1], od[:, 2]), color=eplt.PALETTE["ugv_model"], label="xy-only")
    eplt.plot_cov_ellipses(ax, od[:, 1:3], od[:, 6:9], step=10, label="2-sigma")
    eplt.paint_quads(ax, run.truth["quad_pos"], run.truth["quad_rpy"], t=run.truth["t"])
    assert ax.get_xlabel() == "x east (m)"
    assert ax.get_ylabel() == "y north (m)"
    plt.close(fig)


def test_mission_overlays_and_3d_scene(tmp_path: Path) -> None:
    """Mission overlays preserve xlim, leave twinx free, and 3D scene renders Foxglove views."""
    replay_root, runs_root = _stage_synthetic_run(tmp_path)
    run = eplt.load_run(replay_root, runs_root=runs_root)
    t = run.signals["ugv_odom"][:, 0]

    fig, (ax0, ax1) = plt.subplots(2, 1, sharex=True)
    ax0.plot(t, np.sin(t))
    xlo, xhi = ax0.get_xlim()
    patches_trk = eplt.overlay_mission(ax0, run, kind="track")
    patches_phs = eplt.overlay_mission(ax1, run, kind="phase")
    patches_drv = eplt.overlay_mission(ax1, run, kind="drive")
    assert len(patches_trk) >= 2
    assert len(patches_phs) >= 1
    assert len(patches_drv) >= 1
    assert ax0.get_xlim() == (xlo, xhi)
    plt.close(fig)

    fig3 = plt.figure()
    ax3 = fig3.add_subplot(111, projection="3d")
    eplt.plot_scene_3d(run, ax=ax3)
    assert ax3.get_zlabel() == "z up (m)"
    plt.close(fig3)


def test_scene_3d_gif(tmp_path: Path) -> None:
    """3D scene GIF bytes have the requested frame count."""
    import io

    from PIL import Image

    replay_root, runs_root = _stage_synthetic_run(tmp_path)
    run = eplt.load_run(replay_root, runs_root=runs_root)
    with Image.open(io.BytesIO(eplt.scene_3d_gif(run, n_frames=3, fps=2))) as im:
        assert im.n_frames == 3
