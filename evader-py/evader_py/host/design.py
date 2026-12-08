"""Pre-run config-driven design automation CLI (Declare -> Fit -> Synthesize).

python -m evader_py.host.design CONFIG.json --out DIR [--jobs N]
"""

from __future__ import annotations

import argparse
import json
import math
from collections.abc import Mapping
from dataclasses import replace
from pathlib import Path
from typing import Any

from evader_py.estimation.beacon_detector import detector_descriptor, quat_xyzw
from evader_py.estimation.car_dynamics import car_descriptor
from evader_py.estimation.defaults import (
    SIM_LED_LAYOUT_BODY,
    bore_camera,
    example_parameters,
)
from evader_py.estimation.ekf import (
    _POSE_STD,
    BRINGUP_SIGMA_C_PX,
    PROCESS_NOISE_STD,
    estimator_descriptor,
)
from evader_py.estimation.rc_mapping import rc_mapping_descriptor
from evader_py.geom.pinhole_frames import beacon_descriptor, camera_descriptor, load_camera
from evader_py.guidance.viewing_follow import FollowGains, follow_descriptor
from evader_py.host.manifest import build_run_manifest, write_manifest
from evader_py.host.pipeline import StageHooks, run_prerun
from evader_py.host.plant.quad import NavigationError, QuadParameters, quad_descriptor


def parse_ardupilot_parm(path: Path) -> dict[str, float]:
    """Parse key/value pairs from an ArduPilot ``.parm`` file."""
    out: dict[str, float] = {}
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        parts = line.replace(",", " ").split()
        if len(parts) >= 2:
            try:
                out[parts[0]] = float(parts[1])
            except ValueError:
                continue
    return out


def _declare_camera(cfg: Mapping[str, Any]) -> dict[str, Any]:
    if cfg.get("descriptor_file"):
        _, loaded = load_camera(Path(str(cfg["descriptor_file"])))
        desc = json.loads(json.dumps(loaded))
        if "fps" in cfg:
            desc["params"]["fps"] = float(cfg["fps"])
        else:
            desc["params"].setdefault("fps", 30.0)
        return desc

    cam = bore_camera()
    if "width_px" in cfg or "height_px" in cfg:
        cam = replace(
            cam,
            width=int(cfg.get("width_px", cam.width)),
            height=int(cfg.get("height_px", cam.height)),
        )
    desc = camera_descriptor(cam)
    desc["params"]["fps"] = float(cfg.get("fps", 30.0))
    return desc


def write_mounts_yaml(
    camera_desc: Mapping[str, Any],
    path: Path,
    *,
    parent: str = "uav/base_link",
    child: str | None = None,
) -> Path:
    """Emit a companion static-TF mount YAML from a validated ``camera`` descriptor."""
    params = camera_desc["params"]
    raw_name = str(params.get("camera_name", "bore_ir"))
    cam_name = "bore_ir" if raw_name == "bore" else raw_name
    mount = params["mount"]
    off = mount["offset_body_m"]
    xyz = [float(off["x_m"]), float(off["y_m"]), float(off["z_m"])]
    qx, qy, qz, qw = quat_xyzw(mount["rotation_body_from_optical"])
    child_frame = child or f"uav/{cam_name}_optical"
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        f"{cam_name}:",
        f"  parent: {parent}",
        f"  child: {child_frame}",
        f"  xyz: [{xyz[0]:.8g}, {xyz[1]:.8g}, {xyz[2]:.8g}]",
        f"  quat_xyzw: [{qx:.8f}, {qy:.8f}, {qz:.8f}, {qw:.8f}]",
        "",
    ]
    path.write_text("\n".join(lines), encoding="utf-8")
    return path


def _declare_beacon(cfg: Mapping[str, Any]) -> dict[str, Any]:
    height_m = float(cfg.get("beacon_height_m", 0.13))
    layout = cfg.get("led_positions_body_m", SIM_LED_LAYOUT_BODY)
    return beacon_descriptor(height_m, layout)


def _declare_car(cfg: Mapping[str, Any]) -> dict[str, Any]:
    params = example_parameters()
    dt_s = float(cfg.get("process_dt_s", 1.0 / 30.0))
    return car_descriptor(params, dt_s=dt_s)


def _declare_rc_mapping(cfg: Mapping[str, Any]) -> dict[str, Any]:
    parm_vals: dict[str, float] = {}
    if cfg.get("parm_file"):
        parm_path = Path(str(cfg["parm_file"]))
        if parm_path.is_file():
            parm_vals = parse_ardupilot_parm(parm_path)

    steer_ch = int(cfg.get("steer_channel", parm_vals.get("RCMAP_ROLL", 1)))
    throttle_ch = int(cfg.get("throttle_channel", parm_vals.get("RCMAP_THROTTLE", 3)))

    def _ch_tuple(ch: int, key: str) -> list[int]:
        if key in cfg:
            return [int(v) for v in cfg[key]]
        return [
            int(parm_vals.get(f"RC{ch}_MIN", 1100)),
            int(parm_vals.get(f"RC{ch}_TRIM", 1500)),
            int(parm_vals.get(f"RC{ch}_MAX", 1900)),
            int(parm_vals.get(f"RC{ch}_DZ", 30)),
        ]

    rev = bool(
        cfg.get("steering_reversed_when_reversing", int(parm_vals.get("PILOT_STEER_TYPE", 0)) == 0)
    )
    return rc_mapping_descriptor(
        steer_channel=steer_ch,
        throttle_channel=throttle_ch,
        steer_rc=_ch_tuple(steer_ch, "steer_rc"),
        throttle_rc=_ch_tuple(throttle_ch, "throttle_rc"),
        steering_reversed_when_reversing=rev,
    )


def _fit_camera(
    cur: Mapping[str, Any], cap: Mapping[str, Any], _all: Mapping[str, Any]
) -> dict[str, Any]:
    desc = json.loads(json.dumps(cur))
    if "sigma_c_px" in cap:
        desc.setdefault("noise", {})["sigma_c_px"] = float(cap["sigma_c_px"])
    else:
        desc.setdefault("noise", {}).setdefault("sigma_c_px", float(BRINGUP_SIGMA_C_PX))
    return desc


def _fit_detector(
    _cur: Mapping[str, Any], cap: Mapping[str, Any], _all: Mapping[str, Any]
) -> dict[str, Any]:
    return detector_descriptor(
        min_matched=int(cap.get("min_matched", 4)),
        centroid_std_px=float(cap.get("centroid_std_px", BRINGUP_SIGMA_C_PX)),
        pose_std=cap.get("pose_std", _POSE_STD),
    )


def _fit_quad(
    _cur: Mapping[str, Any], cap: Mapping[str, Any], _all: Mapping[str, Any]
) -> dict[str, Any]:
    qp = QuadParameters(
        tau_s=float(cap.get("tau_s", QuadParameters().tau_s)),
        drag_per_m=float(cap.get("drag_per_m", QuadParameters().drag_per_m)),
        max_tilt_rad=float(cap.get("max_tilt_rad", QuadParameters().max_tilt_rad)),
    )
    ne = NavigationError(
        attitude_bias_std_rad=float(cap.get("attitude_bias_std_rad", 0.0)),
        attitude_noise_rad=float(cap.get("attitude_noise_rad", 0.0)),
        position_noise_m=float(cap.get("position_noise_m", 0.0)),
    )
    return quad_descriptor(qp, ne)


def _synthesize_estimator(
    _cur: Mapping[str, Any], tgt: Mapping[str, Any], fitted: Mapping[str, Any]
) -> dict[str, Any]:
    cam_noise = fitted.get("camera", {}).get("noise", {})
    sigma_c = float(cam_noise.get("sigma_c_px", BRINGUP_SIGMA_C_PX))
    car_dt = float(fitted.get("car", {}).get("params", {}).get("process_dt_s", 1.0 / 30.0))
    # Derive pixel gate from sigma_c + design margin target when not explicitly pinned.
    gate_px = float(tgt.get("gate_px", max(5.0, 10.0 * sigma_c)))
    return estimator_descriptor(
        process_dt_s=car_dt,
        cam_sigma_px=sigma_c,
        gate_px=gate_px,
        lost_after_s=float(tgt.get("lost_after_s", 5.0)),
        locked_hold_s=float(tgt.get("locked_hold_s", 1.5)),
        initial_std=tgt.get("initial_std", [0.05, 0.05, 0.02, 0.5]),
        process_noise_std=tgt.get("process_noise_std", PROCESS_NOISE_STD),
    )


def _synthesize_follow(
    _cur: Mapping[str, Any], tgt: Mapping[str, Any], _fitted: Mapping[str, Any]
) -> dict[str, Any]:
    gains = FollowGains(
        kp=float(tgt.get("kp_per_s", 0.5)),
        kff=float(tgt.get("kff", 1.0)),
        kz=float(tgt.get("kz_per_s", 0.5)),
        height_m=float(tgt.get("height_m", 20.0)),
        v_max=float(tgt.get("v_max_mps", 5.0)),
        vz_max=float(tgt.get("vz_max_mps", 2.0)),
        k_yaw=float(tgt.get("k_yaw_per_m", 0.5)),
        yaw_rate_max=float(tgt.get("yaw_rate_max_radps", 1.0)),
        trail=tuple((float(s), float(d)) for s, d in tgt.get("trail", [[0.0, 0.0]])),
    )
    return follow_descriptor(gains)


def _synthesize_fpv_warp(
    _cur: Mapping[str, Any], tgt: Mapping[str, Any], fitted: Mapping[str, Any]
) -> dict[str, Any]:
    fps = float(fitted.get("camera", {}).get("params", {}).get("fps", 30.0))
    cutoff_hz = float(tgt.get("cutoff_hz", 1.0))
    dt = 1.0 / max(fps, 1e-6)
    alpha = 1.0 - math.exp(-2.0 * math.pi * cutoff_hz * dt)
    return {
        "name": "fpv_attitude_warp",
        "base": "fpv_attitude_warp_v1",
        "params": {
            "cutoff_hz": cutoff_hz,
            "attitude_alpha": float(alpha),
        },
    }


def default_design_components() -> list[StageHooks]:
    """Return the default pre-run component hooks for EvaderSim."""
    return [
        StageHooks(name="camera", declare=_declare_camera, fit=_fit_camera),
        StageHooks(name="beacon", declare=_declare_beacon),
        StageHooks(name="car", declare=_declare_car),
        StageHooks(name="rc_mapping", declare=_declare_rc_mapping),
        StageHooks(name="detector", fit=_fit_detector),
        StageHooks(name="quad", fit=_fit_quad),
        StageHooks(name="estimator", synthesize=_synthesize_estimator),
        StageHooks(name="follow", synthesize=_synthesize_follow),
        StageHooks(name="fpv_attitude_warp", synthesize=_synthesize_fpv_warp),
    ]


def run_design(
    config_path: Path,
    out_dir: Path,
    *,
    jobs: int | None = None,
) -> dict[str, dict[str, Any]]:
    """Run the 3-stage pre-run pipeline from ``config_path`` and write ``out_dir/models/``."""
    cfg = json.loads(config_path.read_text(encoding="utf-8"))
    models_dir = out_dir / "models"
    resolved = run_prerun(cfg, default_design_components(), models_dir=models_dir, max_workers=jobs)
    if "camera" in resolved:
        config_name = str(cfg.get("config_name", cfg.get("design_id", config_path.stem)))
        mounts_path = (
            Path(str(cfg["mounts_out"]))
            if cfg.get("mounts_out")
            else out_dir / "config" / "mounts" / f"{config_name}.yaml"
        )
        write_mounts_yaml(resolved["camera"], mounts_path)
    manifest = build_run_manifest(
        run_id=str(cfg.get("design_id", config_path.stem)),
        descriptors=resolved,
        base_dir=out_dir,
    )
    write_manifest(out_dir / "design_manifest.json", manifest)
    return resolved


def main(argv: list[str] | None = None) -> int:
    """CLI entry point for pre-run design automation."""
    parser = argparse.ArgumentParser(
        prog="python -m evader_py.host.design",
        description="Run config-driven pre-run design automation (Declare -> Fit -> Synthesize)",
    )
    parser.add_argument("config", type=Path, help="Design configuration JSON file")
    parser.add_argument(
        "--out", required=True, type=Path, help="Output directory for models/ and manifest"
    )
    parser.add_argument("--jobs", type=int, default=None, help="Thread pool worker count")
    args = parser.parse_args(argv)
    run_design(args.config, args.out, jobs=args.jobs)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
