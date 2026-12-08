"""Tests for modelling-core contract: descriptors, manifest hashing, weight versions, and strict per-model IO."""

from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from evader_py.estimation.beacon_detector import load_detector, save_detector
from evader_py.estimation.car_dynamics import (
    PACEJKA,
    car_descriptor,
    car_from_descriptor,
    load_car,
    save_car,
)
from evader_py.estimation.defaults import (
    SIM_LED_LAYOUT_BODY,
    bore_camera,
    example_parameters,
)
from evader_py.estimation.ekf import _POSE_STD, PROCESS_NOISE_STD, load_estimator, save_estimator
from evader_py.estimation.rc_mapping import load_rc_mapping, save_rc_mapping
from evader_py.geom.pinhole_frames import (
    camera_descriptor,
    camera_from_descriptor,
    load_beacon,
    load_camera,
    save_beacon,
    save_camera,
)
from evader_py.guidance.viewing_follow import FollowGains, load_follow, save_follow
from evader_py.host.descriptors import (
    list_descriptors,
    read_descriptor,
    read_descriptors_dir,
    write_descriptor,
    write_descriptors_dir,
)
from evader_py.host.manifest import (
    WeightsIntegrityError,
    WeightsVersionError,
    descriptor_hashes,
    file_sha256,
    resolve_weights_path,
)
from evader_py.host.plant.quad import NavigationError, QuadParameters, load_quad, save_quad


def test_descriptors_roundtrip_and_enumerate(tmp_path: Path) -> None:
    """Plain JSON read/write/list works without instantiating models or injecting defaults."""
    models_dir = tmp_path / "models"
    raw = {"name": "custom", "base": "custom_v1", "params": {"gain": 2.5}}
    write_descriptor(raw, models_dir / "custom.json")
    assert list_descriptors(models_dir) == {"custom": models_dir / "custom.json"}
    assert read_descriptor(models_dir / "custom.json") == raw
    assert read_descriptors_dir(models_dir) == {"custom": raw}

    write_descriptors_dir(models_dir, {"other": {"name": "other", "base": "o_v1", "params": {}}})
    assert sorted(list_descriptors(models_dir)) == ["custom", "other"]


def test_resolve_weights_path_strict_lookup(tmp_path: Path) -> None:
    """Version lookup returns exact paths without loading weights and rejects unknown versions."""
    v1_dir = tmp_path / "detector" / "v1"
    v1_dir.mkdir(parents=True)
    ckpt = v1_dir / "model.onnx"
    ckpt.write_bytes(b"fake-onnx-bytes")

    assert resolve_weights_path(tmp_path, "detector", "v1") == v1_dir
    assert resolve_weights_path(tmp_path, "detector", "v1", "model.onnx") == ckpt

    with pytest.raises(WeightsVersionError):
        resolve_weights_path(tmp_path, "detector", "v2")
    with pytest.raises(WeightsVersionError):
        resolve_weights_path(tmp_path, "detector", "v1", "missing.onnx")


def test_descriptor_hashes_weights_verification(tmp_path: Path) -> None:
    """Manifest hashing verifies weights digest, errors on mismatch, and marks missing as unverified."""
    wfile = tmp_path / "weights.bin"
    wfile.write_bytes(b"weights-payload")
    good_sha = file_sha256(wfile)

    desc_ok = {
        "name": "detector",
        "base": "nn_v1",
        "params": {"min_matched": 4},
        "weights": {"path": "weights.bin", "sha256": good_sha},
    }
    h_ok = descriptor_hashes(desc_ok, base_dir=tmp_path)
    assert h_ok["weights_sha256"] == good_sha
    assert h_ok["weights_status"] == "verified"

    desc_bad = {
        "name": "detector",
        "base": "nn_v1",
        "params": {"min_matched": 4},
        "weights": {"path": "weights.bin", "sha256": "0" * 64},
    }
    with pytest.raises(WeightsIntegrityError):
        descriptor_hashes(desc_bad, base_dir=tmp_path)

    desc_missing = {
        "name": "detector",
        "base": "nn_v1",
        "params": {"min_matched": 4},
        "weights": {"path": "absent.bin", "sha256": good_sha},
    }
    h_miss = descriptor_hashes(desc_missing, base_dir=tmp_path)
    assert h_miss["weights_sha256"] == good_sha
    assert h_miss["weights_status"] == "unverified"


def test_per_model_io_strict_validation(tmp_path: Path) -> None:
    """Typed model consumers round-trip cleanly and raise on missing required fields."""
    car_path = tmp_path / "car.json"
    save_car(example_parameters(), car_path, dt_s=0.05)
    params, dt_s, desc = load_car(car_path)
    assert dt_s == pytest.approx(0.05)
    assert params.mass == pytest.approx(example_parameters().mass)
    assert desc["name"] == "car"

    broken_car = car_descriptor(example_parameters())
    del broken_car["params"]["mass_kg"]
    with pytest.raises(KeyError):
        car_from_descriptor(broken_car)

    broken_cam = camera_descriptor(bore_camera())
    del broken_cam["params"]["mount"]["offset_body_m"]
    with pytest.raises(KeyError):
        camera_from_descriptor(broken_cam)


def test_all_models_roundtrip_standard_json_without_dummy_noise(tmp_path: Path) -> None:
    """Every supported model configuration serializes as strict RFC 8259 JSON and round-trips."""
    # 1. Car: unlimited throttle_slew (inf -> null -> inf) and Pacejka tire with finite slew
    car_inf_path = tmp_path / "car_inf.json"
    car_inf_desc = save_car(example_parameters(), car_inf_path, dt_s=0.05)
    assert "noise" not in car_inf_desc
    assert json.dumps(car_inf_desc, allow_nan=False)
    car_inf, dt_inf, _ = load_car(car_inf_path)
    assert math.isinf(car_inf.throttle_slew) and dt_inf == pytest.approx(0.05)

    pacejka_params = replace(
        example_parameters(),
        tire=PACEJKA,
        throttle_slew=2.5,
        pacejka_front=(10.0, 1.9, 15.0),
        pacejka_rear=(11.0, 1.8, 16.0),
    )
    car_pac_path = tmp_path / "car_pac.json"
    car_pac_desc = save_car(pacejka_params, car_pac_path, dt_s=0.04)
    assert json.dumps(car_pac_desc, allow_nan=False)
    car_pac, dt_pac, _ = load_car(car_pac_path)
    assert car_pac.tire == PACEJKA
    assert car_pac.throttle_slew == pytest.approx(2.5)
    assert car_pac.pacejka_front == (10.0, 1.9, 15.0)
    assert car_pac.pacejka_rear == (11.0, 1.8, 16.0)
    assert dt_pac == pytest.approx(0.04)

    # 2. Camera: undistorted + distorted
    cam_path = tmp_path / "camera.json"
    cam_desc = save_camera(bore_camera(), cam_path)
    assert "noise" not in cam_desc
    assert json.dumps(cam_desc, allow_nan=False)
    cam_rt, _ = load_camera(cam_path)
    assert cam_rt.dist is None and cam_rt.width == bore_camera().width

    cam_dist = replace(bore_camera(), dist=np.array([-0.12, 0.03, 0.001, -0.002, 0.0]))
    cam_dist_path = tmp_path / "camera_dist.json"
    save_camera(cam_dist, cam_dist_path)
    cam_dist_rt, _ = load_camera(cam_dist_path)
    assert cam_dist_rt.dist is not None
    assert np.allclose(cam_dist_rt.dist, cam_dist.dist)

    # 3. Beacon (no dummy noise)
    bcn_path = tmp_path / "beacon.json"
    bcn_desc = save_beacon(bcn_path, beacon_height_m=0.13, led_positions_body_m=SIM_LED_LAYOUT_BODY)
    assert "noise" not in bcn_desc
    assert json.dumps(bcn_desc, allow_nan=False)
    bh, blayout, _ = load_beacon(bcn_path)
    assert bh == pytest.approx(0.13) and np.allclose(blayout, SIM_LED_LAYOUT_BODY)

    # 4. Detector (carries real noise)
    det_path = tmp_path / "detector.json"
    det_desc = save_detector(det_path, min_matched=4, centroid_std_px=0.35, pose_std=_POSE_STD)
    assert "noise" in det_desc and json.dumps(det_desc, allow_nan=False)
    assert load_detector(det_path)["noise"]["centroid_std_px"] == pytest.approx(0.35)

    # 5. Estimator (Q/R live in params; no dummy noise)
    est_path = tmp_path / "estimator.json"
    est_desc = save_estimator(
        est_path,
        process_dt_s=0.05,
        cam_sigma_px=0.3,
        gate_px=12.0,
        lost_after_s=5.0,
        locked_hold_s=1.5,
        initial_std=[0.05, 0.05, 0.02, 0.5],
        process_noise_std=PROCESS_NOISE_STD,
    )
    assert "noise" not in est_desc and json.dumps(est_desc, allow_nan=False)
    assert load_estimator(est_path)["params"]["association"]["gate_px"] == pytest.approx(12.0)

    # 6. Quad (carries real nav noise)
    quad_path = tmp_path / "quad.json"
    quad_desc = save_quad(QuadParameters(), NavigationError(0.01, 0.02, 0.05), quad_path)
    assert "noise" in quad_desc and json.dumps(quad_desc, allow_nan=False)
    qp, ne, _ = load_quad(quad_path)
    assert qp == QuadParameters() and ne.position_noise_m == pytest.approx(0.05)

    # 7. Follow & 8. RC mapping (controllers; no noise)
    fg = FollowGains(
        kp=0.5,
        kff=1.0,
        kz=0.5,
        height_m=20.0,
        v_max=5.0,
        vz_max=2.0,
        k_yaw=0.5,
        yaw_rate_max=1.0,
        trail=((0.0, 0.0), (5.0, 2.0)),
    )
    fol_path = tmp_path / "follow.json"
    fol_desc = save_follow(fg, fol_path)
    assert "noise" not in fol_desc and json.dumps(fol_desc, allow_nan=False)
    assert load_follow(fol_path)[0] == fg

    rc_path = tmp_path / "rc_mapping.json"
    rc_desc = save_rc_mapping(
        rc_path,
        steer_channel=1,
        throttle_channel=3,
        steer_rc=[1100, 1500, 1900, 30],
        throttle_rc=[1100, 1500, 1900, 30],
        steering_reversed_when_reversing=True,
    )
    assert "noise" not in rc_desc and json.dumps(rc_desc, allow_nan=False)
    steer_ch, throttle_ch, rev, _ = load_rc_mapping(rc_path)
    assert steer_ch.trim == 1500 and throttle_ch.maximum == 1900 and rev is True
