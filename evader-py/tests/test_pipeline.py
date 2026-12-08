"""Tests for pre-run stage runners, post-run stage parsing, and design CLI."""

from __future__ import annotations

import json
import threading
import time
from dataclasses import replace
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from evader_py.estimation.car_dynamics import load_car
from evader_py.estimation.defaults import bore_camera
from evader_py.estimation.rc_mapping import load_rc_mapping
from evader_py.geom.pinhole_frames import load_beacon, load_camera, save_camera
from evader_py.host.design import run_design
from evader_py.host.pipeline import StageHooks, run_prerun
from evader_py.host.postrun import parse_stages
from evader_py.host.replay_io import is_valid_replay, list_valid_replays


def test_parse_stages_aliases() -> None:
    """Stage shorthands expand to ordered unique p1..p4 tokens."""
    assert parse_stages("p1") == ("p1",)
    assert parse_stages("p2-p4") == ("p2", "p3", "p4")
    assert parse_stages("p1-p4") == ("p1", "p2", "p3", "p4")
    assert parse_stages("p1,p3") == ("p1", "p3")
    with pytest.raises(ValueError):
        parse_stages("p5")


def test_list_valid_replays_skips_quarantine(tmp_path: Path) -> None:
    """list_valid_replays keeps structured runs and drops quarantine markers."""
    good = tmp_path / "good"
    bad = tmp_path / "bad"
    for folder in (good, bad):
        (folder / "series").mkdir(parents=True)
        (folder / "manifest.json").write_text("{}\n")
        (folder / "series" / "estimates.jsonl").write_text("{}\n")
        (folder / "series" / "truth.jsonl").write_text("{}\n")
    (bad / "quarantine.json").write_text("{}\n")
    assert is_valid_replay(good)
    assert not is_valid_replay(bad)
    assert list_valid_replays(tmp_path) == [good]


def test_prerun_stage_barriers_under_concurrency() -> None:
    """Every stage-2 fit sees all stage-1 declares; every stage-3 synthesize sees all stage-2 fits."""
    events: list[str] = []
    lock = threading.Lock()

    def slow_declare(cfg: dict[str, Any]) -> dict[str, Any]:
        time.sleep(0.03)
        with lock:
            events.append("declare:a")
        return {"val": cfg["x"]}

    def fast_declare(cfg: dict[str, Any]) -> dict[str, Any]:
        with lock:
            events.append("declare:b")
        return {"val": cfg["y"]}

    def fit_b(cur: dict[str, Any], _cap: dict[str, Any], all_dec: dict[str, Any]) -> dict[str, Any]:
        assert "a" in all_dec and "b" in all_dec
        with lock:
            events.append("fit:b")
        return {"sum": cur["val"] + all_dec["a"]["val"]}

    def synth_c(
        _cur: dict[str, Any], _tgt: dict[str, Any], all_fit: dict[str, Any]
    ) -> dict[str, Any]:
        assert all_fit["b"]["sum"] == 7
        with lock:
            events.append("synth:c")
        return {"derived": all_fit["b"]["sum"] * 2}

    hooks = [
        StageHooks(name="a", declare=slow_declare),
        StageHooks(name="b", declare=fast_declare, fit=fit_b),
        StageHooks(name="c", synthesize=synth_c),
    ]
    out = run_prerun({"specs": {"a": {"x": 3}, "b": {"y": 4}}}, hooks, max_workers=3)
    assert out["c"]["derived"] == 14
    assert events.index("declare:a") < events.index("fit:b")
    assert events.index("declare:b") < events.index("fit:b")
    assert events.index("fit:b") < events.index("synth:c")


def test_design_cli_end_to_end(tmp_path: Path) -> None:
    """Pre-run design automation emits strict-valid model descriptors and a manifest."""
    parm_file = tmp_path / "ugv.parm"
    parm_file.write_text("RC1_MIN 1120\nRC1_TRIM 1510\nRC1_MAX 1890\nRC1_DZ 25\n", encoding="utf-8")

    cfg_path = tmp_path / "design.json"
    cfg_path.write_text(
        json.dumps(
            {
                "design_id": "test_design",
                "specs": {
                    "camera": {"width_px": 1280, "height_px": 800, "fps": 30.0},
                    "beacon": {"beacon_height_m": 0.13},
                    "car": {"process_dt_s": 0.05},
                    "rc_mapping": {"parm_file": str(parm_file)},
                },
                "captures": {"camera": {"sigma_c_px": 0.4}},
                "targets": {"fpv_attitude_warp": {"cutoff_hz": 2.0}},
            }
        ),
        encoding="utf-8",
    )

    out_dir = tmp_path / "out"
    resolved = run_design(cfg_path, out_dir, jobs=4)
    assert (out_dir / "design_manifest.json").is_file()
    assert "estimator" in resolved
    assert resolved["estimator"]["params"]["measurement_noise"]["cam_sigma_px"] == 0.4

    # Every emitted model descriptor loads cleanly through its strict per-model loader
    _, dt_s, _ = load_car(out_dir / "models" / "car.json")
    assert dt_s == 0.05
    geom, _ = load_camera(out_dir / "models" / "camera.json")
    assert geom.width == 1280
    height_m, _, _ = load_beacon(out_dir / "models" / "beacon.json")
    assert height_m == 0.13
    steer_ch, _, _, _ = load_rc_mapping(out_dir / "models" / "rc_mapping.json")
    assert steer_ch.minimum == 1120 and steer_ch.trim == 1510
    mounts_yaml = out_dir / "config" / "mounts" / "test_design.yaml"
    assert mounts_yaml.is_file()
    text = mounts_yaml.read_text(encoding="utf-8")
    assert "parent: uav/base_link" in text
    assert "child: uav/bore_ir_optical" in text
    assert "xyz: [0, 0, -0.05]" in text


def test_design_preserves_supplied_camera_descriptor(tmp_path: Path) -> None:
    """Supplied camera.json via specs.camera.descriptor_file is preserved and emitted to mounts."""
    supplied = replace(
        bore_camera(),
        f_px=987.5,
        dist=np.array([-0.12, 0.03, 0.001, -0.002, 0.0]),
        position_body_m=np.array([0.02, -0.01, -0.06]),
        source="external_cal_test",
    )
    cam_path = tmp_path / "supplied_camera.json"
    save_camera(supplied, cam_path, noise={"sigma_c_px": 0.25})

    cfg_path = tmp_path / "design.json"
    cfg_path.write_text(
        json.dumps(
            {
                "design_id": "field_cal",
                "specs": {"camera": {"descriptor_file": str(cam_path), "fps": 60.0}},
            }
        ),
        encoding="utf-8",
    )

    out_dir = tmp_path / "out"
    resolved = run_design(cfg_path, out_dir, jobs=2)
    geom, desc = load_camera(out_dir / "models" / "camera.json")
    assert geom.f_px == 987.5
    assert geom.source == "external_cal_test"
    assert geom.dist is not None and np.allclose(geom.dist, [-0.12, 0.03, 0.001, -0.002, 0.0])
    assert np.allclose(geom.position_body_m, [0.02, -0.01, -0.06])
    assert desc["params"]["fps"] == 60.0
    assert resolved["camera"]["noise"]["sigma_c_px"] == 0.25

    mounts_text = (out_dir / "config" / "mounts" / "field_cal.yaml").read_text(encoding="utf-8")
    assert "xyz: [0.02, -0.01, -0.06]" in mounts_text
