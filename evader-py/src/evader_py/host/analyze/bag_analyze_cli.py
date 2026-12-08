#!/usr/bin/env python
"""Analyze one bag: the filter and the follow law, written to one folder.

    python -m evader_py.host.analyze.bag_analyze_cli path/to/bag.mcap
    python -m evader_py.host.analyze.bag_analyze_cli path/to/bag.mcap --params path/to/override.yaml
    python -m evader_py.host.analyze.bag_analyze_cli path/to/bag.mcap --params path/to/override.yaml --truth path/to/truth.jsonl

Parameters come from the bag. ``--params`` replaces only the keys in that file.
``--truth`` is the only truth source when it is set. With no flag, truth comes
from the bag, else from ``truth_<stamp>.jsonl`` beside that bag, else from
``truth.jsonl`` beside that bag, else none. None still runs both replays.
"""

from __future__ import annotations

import argparse
import json
import logging
import math
from dataclasses import replace
from pathlib import Path
from typing import Any

import yaml

from evader_py.estimation.beacon_detector import detector_descriptor
from evader_py.estimation.car_dynamics import (
    KINEMATIC,
    RK2,
    Model,
    car_descriptor,
    car_from_descriptor,
)
from evader_py.estimation.defaults import (
    bore_camera,
    rover_platform,
)
from evader_py.estimation.ekf import (
    _POSE_STD,
    BRINGUP_SIGMA_C_PX,
    PROCESS_NOISE_STD,
    estimator_descriptor,
)
from evader_py.estimation.rc_mapping import RcChannel, rc_mapping_descriptor
from evader_py.geom.pinhole_frames import CameraGeometry, beacon_descriptor, camera_descriptor
from evader_py.guidance.viewing_follow import FollowGains, follow_descriptor
from evader_py.host.analyze.bag_filter_replay import build_p1_bundle, join_tracking, replay_tracking
from evader_py.host.analyze.companion_bag_reader import (
    CONSISTENCY_TOPICS,
    DETECTOR_CONFIG_TOPIC,
    ESTIMATOR_CONFIG_TOPIC,
    open_record,
    session_stamp,
)
from evader_py.host.analyze.replay_folder_writer import write_json, write_replay_folder
from evader_py.host.analyzers import analyze_all
from evader_py.host.manifest import build_run_manifest, find_env_sw_for_bag
from evader_py.host.plant.quad import NavigationError, QuadParameters, quad_descriptor
from evader_py.host.truth_keys import normalize_truth_row


def build_descriptors_from_replay(
    params: dict[str, Any],
    *,
    noise: dict[str, Any] | None = None,
    camera: CameraGeometry | None = None,
    follow_gains: FollowGains | None = None,
) -> dict[str, dict[str, Any]]:
    """Build all 8 component descriptors for a P1 replay, explicitly resolving defaults."""
    _ = noise
    cam_geom = camera
    if cam_geom is None and "camera_intrinsics" in params:
        intr = params["camera_intrinsics"]
        cam_geom = replace(
            bore_camera(),
            f_px=float(intr["fx"]),
            cx=float(intr["cx"]),
            cy=float(intr["cy"]),
            dist=None,
        )
    if cam_geom is None:
        cam_geom = bore_camera()
    fg = (
        FollowGains(
            kp=0.5,
            kff=1.0,
            kz=0.5,
            height_m=20.0,
            v_max=5.0,
            vz_max=2.0,
            k_yaw=0.5,
            yaw_rate_max=1.0,
            trail=((0.0, 0.0),),
        )
        if follow_gains is None
        else follow_gains
    )
    configured_centroid_std = float(params.get("cam_sigma_px", BRINGUP_SIGMA_C_PX))
    platform = rover_platform(params.get("rover_model"))
    led_layout = params.get("led_positions_body_m", platform.led_layout_body)
    beacon_height = float(params.get("beacon_height_m", platform.beacon_height_m))
    if params.get("car_descriptor") is not None:
        car_params, _ = car_from_descriptor(params["car_descriptor"])
    else:
        car_params = platform.parameters()
    return {
        "car": car_descriptor(car_params, dt_s=float(params["process_dt_s"])),
        "camera": camera_descriptor(cam_geom),
        "beacon": beacon_descriptor(beacon_height, led_layout),
        "detector": detector_descriptor(
            min_matched=4, centroid_std_px=configured_centroid_std, pose_std=_POSE_STD
        ),
        "estimator": estimator_descriptor(
            process_dt_s=float(params["process_dt_s"]),
            cam_sigma_px=configured_centroid_std,
            gate_px=float(params["gate_px"]),
            lost_after_s=float(params["lost_after_s"]),
            locked_hold_s=float(params.get("locked_hold_s", 1.5)),
            initial_std=params["initial_std"],
            process_noise_std=params.get("process_noise_std", PROCESS_NOISE_STD),
        ),
        "quad": quad_descriptor(QuadParameters(), NavigationError()),
        "follow": follow_descriptor(fg),
        "rc_mapping": rc_mapping_descriptor(
            steer_channel=int(params["steer_channel"]),
            throttle_channel=int(params["throttle_channel"]),
            steer_rc=params["steer_rc"],
            throttle_rc=params["throttle_rc"],
            steering_reversed_when_reversing=bool(params["steering_reversed_when_reversing"]),
        ),
    }


log = logging.getLogger(__name__)

CONSISTENCY_KEYS = (
    "process_dt_s",
    "beacon_height_m",
    "gate_px",
    "initial_std",
    "lost_after_s",
    "steer_channel",
    "throttle_channel",
    "steer_rc",
    "throttle_rc",
    "steering_reversed_when_reversing",
)
# The node no longer declares these when the rover description supplies them; the
# resolved-config record (or the rover registry for older bags) fills them after this check.
_FILLED_LATER = ("beacon_height_m",)
_PREFERRED = ("ugv_estimator",)
_KEYS = CONSISTENCY_KEYS


class Stop(Exception):
    """A data check failed. The run writes its report and does not continue."""

    def __init__(self, check: str, detail: str) -> None:
        """Record the check that failed and the detail the report prints."""
        super().__init__(detail)
        self.check = check
        self.detail = detail


def _find_run_meta(bag_path: Path) -> dict | None:
    """Locate ``run.json`` written by the sim test runner beside a companion bag."""
    for candidate in (
        bag_path.parent / "run.json",
        bag_path.parent.parent / "run.json",
        bag_path.parent.parent.parent / "run.json",
    ):
        if candidate.is_file():
            try:
                data = json.loads(candidate.read_text())
                if isinstance(data, dict):
                    return data
            except (OSError, json.JSONDecodeError):
                continue
    return None


def execute(
    bag: str | Path,
    params_path: str | Path | None = None,
    truth_path: str | Path | None = None,
    out: str | Path | None = None,
) -> int:
    """Run P1 replay on one bag. Returns 0 when the replay_folder was written, 1 on failure."""
    path = Path(bag)
    run_id = session_stamp(path.name)
    dest = Path(out) if out is not None else analysis_root() / "runs" / run_id
    overlay = Path(params_path) if params_path is not None else None
    truth_file = Path(truth_path) if truth_path is not None else None

    env_sw = find_env_sw_for_bag(path)
    try:
        data = open_record(path)
        missing = [topic for topic in CONSISTENCY_TOPICS if topic not in data["topics"]]
        if missing:
            raise Stop("topics present", "missing " + ", ".join(missing))
        params, origins, _ = _resolve_params(data["params"], overlay)
        assumptions = _apply_resolved_config(params, origins, data, env_sw)
        truth = _resolve_truth(path, data, truth_file)
        if not truth["rows"]:
            raise Stop("truth file", "missing required truth data")
        data.pop("truth", None)
        bundle = build_p1_bundle(data, params, truth["rows"])
    except (Stop, Exception) as exc:
        log.error("analyze: FAIL (%s)", exc)
        check = exc.check if isinstance(exc, Stop) else type(exc).__name__
        write_json(
            dest / "quarantine.json",
            {"reason": str(exc), "check": check, "status": 1, "bag": str(path)},
        )
        return 1

    source = {
        "path": str(path.resolve().parent),
        "name": path.name,
        "stamp": run_id,
        "assumptions": assumptions,
    }
    tracking_rows = None
    tracking_stats = None
    follow_gains = None
    try:
        if overlay is not None:
            raw_overlay = _read_overlay(overlay)
            merged_follow = dict(params)
            merged_follow.update(raw_overlay)
            if all(
                k in merged_follow
                for k in (
                    "follow.kp",
                    "follow.kff",
                    "follow.kz",
                    "follow.height_m",
                    "follow.v_max",
                    "follow.vz_max",
                    "follow.k_yaw",
                    "follow.yaw_rate_max",
                    "follow.trail_m",
                )
            ):
                tr_rec = replay_tracking(data, merged_follow)
                follow_gains = tr_rec["gains"]
                tracking_rows = tr_rec["rows"]
                tracking_stats = join_tracking(tr_rec, truth["rows"]).get("stats")
    except Exception:
        pass

    descriptors = build_descriptors_from_replay(
        bundle["params"],
        noise=bundle["noise"],
        camera=bundle["geometry"],
        follow_gains=follow_gains,
    )
    car_params, car_dt = car_from_descriptor(descriptors["car"])
    car_model = Model(car_params, car_dt, KINEMATIC, RK2)
    run_meta = _find_run_meta(path)
    model_stats, mission_stats = analyze_all(
        descriptors,
        run_id=run_id,
        inputs=bundle["inputs"],
        observations=bundle["observations"],
        estimates=bundle["estimates"],
        truth_rows=bundle["truth"],
        noise_summary=bundle["noise"],
        metrics_summary=bundle["metrics"],
        geometry=bundle["geometry"],
        layout_m=bundle["layout"],
        beacon_height_m=float(bundle["params"]["beacon_height_m"]),
        car_model=car_model,
        bag_data=data,
        raw_truth_rows=truth["rows"],
        tracking_rows=tracking_rows,
        tracking_stats=tracking_stats,
        run_meta=run_meta,
    )
    manifest = build_run_manifest(run_id, descriptors, env_sw=env_sw, source=source)

    write_replay_folder(
        dest,
        source=source,
        params=bundle["params"],
        series={
            "inputs": bundle["inputs"],
            "observations": bundle["observations"],
            "estimates": bundle["estimates"],
            "truth": bundle["truth"],
            "live_estimates": live_estimate_rows(data),
        },
        noise=bundle["noise"],
        metrics=bundle["metrics"],
        manifest=manifest,
        descriptors=descriptors,
        model_stats=model_stats,
        mission_stats=mission_stats,
    )
    return 0


def live_estimate_rows(data: dict) -> list[dict[str, Any]]:
    """The estimate the node published on ``/ugv/odom`` (x, y, yaw), one row per message."""
    return [
        {
            "t": row["t_ns"] * 1e-9,
            "names": ["X", "Y", "phi"],
            "mean": [float(row["xyz"][0]), float(row["xyz"][1]), float(row["yaw"])],
        }
        for row in data.get("odom") or []
    ]


def _apply_resolved_config(
    params: dict[str, Any], origins: dict[str, str], data: dict, env_sw: dict | None
) -> list[str]:
    """Fill rover model, LED layout, beacon height and car from what the companion ran.

    The estimator's latched resolved-config record wins. A ``--params`` overlay key still
    replaces it. A bag without the record (recorded before the record existed) falls back to
    the rover registry entry for the run's environment, and the returned assumption says so.
    """
    configs = data.get("resolved_config") or {}
    est = configs.get(ESTIMATOR_CONFIG_TOPIC)
    det = configs.get(DETECTOR_CONFIG_TOPIC)
    if est is not None:
        if det is not None and det["led_layout_body_m"] != est["led_layout_body_m"]:
            raise Stop(
                "resolved config",
                "beacon_detector and ugv_estimator ran different LED layouts: "
                f"{det['led_layout_body_m']} vs {est['led_layout_body_m']}",
            )
        params["rover_model"] = est["rover_model"]
        params["led_positions_body_m"] = est["led_layout_body_m"]
        if origins.get("beacon_height_m") != "yaml":
            params["beacon_height_m"] = float(est["beacon_height_m"])
        params["car_descriptor"] = est["car"]
        return []

    rover_model = None
    if env_sw and isinstance(env_sw.get("env"), dict):
        rover_model = env_sw["env"].get("rover_model")
    platform = rover_platform(rover_model)
    params.setdefault("rover_model", platform.model)
    params.setdefault("led_positions_body_m", platform.led_layout_body.tolist())
    params.setdefault("beacon_height_m", platform.beacon_height_m)
    return ["legacy_rover_platform_from_env"]


def analysis_root() -> Path:
    """``sim/results/analysis`` when this tree has that layout, otherwise the working directory."""
    starts = [Path.cwd(), Path(__file__).resolve()]
    for start in starts:
        for parent in (start, *start.parents):
            if (parent / "evader-py" / "src" / "evader_py").is_dir() and (parent / "sim").is_dir():
                return parent / "sim" / "results" / "analysis"
    return Path.cwd()


def main(argv: list[str] | None = None) -> int:
    """The command line. ``--out`` replaces the default results folder."""
    parser = argparse.ArgumentParser(
        prog="python -m evader_py.host.analyze",
        description="Replay a bag and write the analysis folder",
    )
    parser.add_argument("bag")
    parser.add_argument("--params", help="yaml overlay; replaces only the keys it contains")
    parser.add_argument("--truth", help="truth jsonl; the only truth source when set")
    parser.add_argument("--out", help="output folder, replaced on each run")
    args = parser.parse_args(argv)
    return execute(args.bag, args.params, args.truth, args.out)


_NODE_DEFAULTS = {
    "initial_std": [0.05, 0.05, 0.02, 0.5],
    "steering_reversed_when_reversing": True,
}


def _resolve_params(
    events: list[dict], overlay: Path | None
) -> tuple[dict[str, object], dict[str, str], list[str]]:
    """Bag values, then the yaml keys. A yaml that does not read is not replaced by the bag."""
    values = dict(_NODE_DEFAULTS)
    values.update(_bag_parameters(events))
    origins = dict.fromkeys(values, "bag")
    unused: list[str] = []
    if overlay is not None:
        laid = _read_overlay(overlay)
        unused = sorted(key for key in laid if key not in _KEYS)
        for key, value in laid.items():
            values[key] = value
            origins[key] = "yaml"
    coerced, problems = _coerce(values)
    if problems:
        raise Stop("parameters resolved", problems)
    return coerced, {key: origins.get(key, "bag") for key in _KEYS}, unused


def _bag_parameters(events: list[dict]) -> dict:
    preferred: dict = {}
    other: dict = {}
    for event in events:
        node = str(event.get("node", ""))
        bucket = preferred if any(name in node for name in _PREFERRED) else other
        bucket[str(event["name"])] = event["value"]
    merged = dict(other)
    merged.update(preferred)
    return merged


def _read_overlay(path: Path) -> dict:
    try:
        document = yaml.safe_load(path.read_text())
    except (OSError, yaml.YAMLError) as exc:
        raise Stop("parameters resolved", f"parameter file does not read: {exc}") from exc
    if not isinstance(document, dict):
        raise Stop("parameters resolved", "parameter file does not read: expected a mapping")
    return _flatten(document)


def _flatten(document: dict, prefix: str = "") -> dict:
    flat: dict = {}
    for key, value in document.items():
        if not isinstance(key, str):
            raise Stop("parameters resolved", "parameter file does not read: keys must be names")
        if key == "ros__parameters" and isinstance(value, dict):
            flat.update(_flatten(value, ""))
            continue
        name = f"{prefix}.{key}" if prefix else key
        if isinstance(value, dict):
            flat.update(_flatten(value, name))
        else:
            flat[name] = value
    return flat


def _coerce(values: dict) -> tuple[dict, str]:
    missing = [key for key in _KEYS if key not in values and key not in _FILLED_LATER]
    bad: list[str] = []
    coerced: dict = {}
    for key in _KEYS:
        if key not in values:
            continue
        value = _usable(key, values[key])
        if value is None:
            bad.append(key)
        else:
            coerced[key] = value
    if not missing and not bad:
        return coerced, ""
    parts = []
    if missing:
        parts.append("missing " + ", ".join(missing))
    if bad:
        parts.append("unusable " + ", ".join(bad))
    return coerced, "; ".join(parts)


def _usable(key: str, value: object) -> object:
    if key in ("steer_channel", "throttle_channel"):
        return _channel(value)
    if key in ("steer_rc", "throttle_rc"):
        return _rc(value)
    if key == "initial_std":
        return _numbers(value, 4, lower=0.0)
    if key == "follow.trail_m":
        return _trail(value)
    if key == "steering_reversed_when_reversing":
        return value if isinstance(value, bool) else None
    return _scalar(key, value)


def _scalar(key: str, value: object) -> float | None:
    number = _finite(value)
    if number is None:
        return None
    if key in ("process_dt_s", "gate_px") and number <= 0.0:
        return None
    if key == "lost_after_s" and number < 0.0:
        return None
    return number


def _finite(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) else None


def _channel(value: object) -> int | None:
    number = _whole(value)
    if number is None or number < 1:
        return None
    return number


def _whole(value: object) -> int | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, int):
        return value
    if isinstance(value, float) and value.is_integer():
        return int(value)
    return None


def _numbers(value: object, count: int, lower: float | None = None) -> list[float] | None:
    if not isinstance(value, (list, tuple)) or len(value) != count:
        return None
    out = []
    for item in value:
        number = _finite(item)
        if number is None or (lower is not None and number < lower):
            return None
        out.append(number)
    return out


def _rc(value: object) -> list[int] | None:
    if not isinstance(value, (list, tuple)) or len(value) != 4:
        return None
    numbers = [_whole(item) for item in value]
    if any(item is None for item in numbers):
        return None
    try:
        RcChannel(*numbers)
    except (TypeError, ValueError):
        return None
    return [int(item) for item in numbers]


def _trail(value: object) -> list[float] | None:
    if not isinstance(value, (list, tuple)) or len(value) < 2 or len(value) % 2:
        return None
    out = []
    for item in value:
        number = _finite(item)
        if number is None:
            return None
        out.append(number)
    return out


def _resolve_truth(bag: Path, data: dict, truth_file: Path | None) -> dict:
    """The held truth. A file that was named and does not read is not replaced."""
    if truth_file is not None:
        rows = _read_truth(truth_file)
        return {"rows": rows, "origin": "file", "path": str(truth_file)}
    bag_rows = data.get("truth") or []
    if bag_rows:
        kept = [row for row in bag_rows if _truth_row(normalize_truth_row(row))]
        if not kept:
            raise Stop("truth file", "truth in the bag does not read")
        return {"rows": kept, "origin": "bag", "path": None}
    for candidate in _siblings(bag):
        if not candidate.is_file():
            continue
        rows = _read_truth(candidate)
        return {"rows": rows, "origin": "sibling", "path": str(candidate)}
    return {"rows": None, "origin": "none", "path": None}


def _siblings(bag: Path) -> tuple[Path, Path]:
    stamp = session_stamp(bag.stem)
    return (bag.parent / f"truth_{stamp}.jsonl", bag.parent / "truth.jsonl")


def _read_truth(path: Path) -> list[dict]:
    try:
        text = path.read_text()
        rows = [
            json_row for line in text.splitlines() if (json_row := _truth_line(line)) is not None
        ]
    except (OSError, ValueError) as exc:
        raise Stop("truth file", f"{path} does not read: {exc}") from exc
    if not rows:
        raise Stop("truth file", f"{path} does not read: no truth rows")
    return rows


def _truth_line(line: str) -> dict | None:
    if not line.strip():
        return None

    row = json.loads(line)
    if not isinstance(row, dict):
        raise ValueError("truth row is not an object")
    row.pop("kind", None)
    if not _truth_row(normalize_truth_row(row)):
        return None
    return row


def _truth_row(row: dict) -> bool:
    try:
        float(row["sim_time"])
        for body in (row["rover"], row["quad"]):
            for key in ("n", "e", "d", "yaw_ned", "roll_enu", "pitch_enu"):
                float(body[key])
    except (KeyError, TypeError, ValueError):
        return False
    return True


if __name__ == "__main__":
    raise SystemExit(main())
