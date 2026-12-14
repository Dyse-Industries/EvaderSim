"""Behavioural per-model and mission analyzers.

Each ``analyze_<name>`` function reads only recorded run series and the
component's descriptor (never model internals), and always includes the active
parameters/noise so no model stats file can ever be empty.
"""

from __future__ import annotations

import itertools
import math
from typing import Any

import numpy as np

from evader_py.estimation.car_dynamics import Model, State
from evader_py.estimation.ekf_measurement import predict_pixels
from evader_py.estimation.run_stats import LEGACY_ID_MAP, RunStatsAccumulator, quat_to_rpy
from evader_py.geom.pinhole_frames import CameraGeometry, body_rotation
from evader_py.host.pipeline import run_stage_pool
from evader_py.host.stats.fits import fit_beacon, fit_block, fit_estimator

TRUTH_NAMES = ("X", "Y", "phi")


def _finite(val: float | None) -> float | None:
    if val is None:
        return None
    f = float(val)
    return f if math.isfinite(f) else None


def _base_stat(desc: dict[str, Any], metrics: dict[str, Any]) -> dict[str, Any]:
    out: dict[str, Any] = {
        "name": desc["name"],
        "base": desc["base"],
        "params": desc.get("params", {}),
        "metrics": metrics,
    }
    if "noise" in desc:
        out["noise"] = desc["noise"]
    return out


def _extract_run_stats(data: dict[str, Any] | None) -> dict[str, float]:
    """Read latest ``/companion/run_stats`` summary, mapping legacy A*/C* IDs."""
    if not data:
        return {}
    summaries = data.get("run_stats") or []
    if not summaries:
        return {}
    latest = summaries[-1]
    names = latest.get("name") or []
    values = latest.get("value") or []
    out: dict[str, float] = {}
    for i, raw_name in enumerate(names):
        if i >= len(values):
            continue
        key = LEGACY_ID_MAP.get(str(raw_name), str(raw_name))
        try:
            v = float(values[i])
        except (TypeError, ValueError):
            continue
        if math.isfinite(v):
            out[key] = v
    return out


def _compute_run_stats_from_bag(
    data: dict[str, Any] | None,
    gate_px: float,
    raw_truth_rows: list[dict[str, Any]] | None = None,
) -> dict[str, float]:
    """Fallback run-stats computation when ``/companion/run_stats`` is absent."""
    if not data:
        return {}
    acc = RunStatsAccumulator(gate_px=float(gate_px), gate_source="replay params")
    for row in data.get("obs") or []:
        acc.on_observation(
            float(row["t_ns"]) * 1e-9, row.get("centroids") or [], bool(row.get("pose_valid"))
        )
    for row in data.get("track") or []:
        acc.on_track_status(int(row["state"]))
    if raw_truth_rows:
        for row in raw_truth_rows:
            quad = row["quad"]
            yaw = math.pi / 2.0 - float(quad["yaw_ned"])
            acc.on_attitude(float(quad["roll_enu"]), float(quad["pitch_enu"]), yaw)
            acc.on_height_m(-float(quad["d"]))
    else:
        for row in data.get("tf") or []:
            qx, qy, qz, qw = row["quat"]
            roll, pitch, yaw = quat_to_rpy(qx, qy, qz, qw)
            acc.on_attitude(roll, pitch, yaw)
            acc.on_height_m(float(row["xyz"][2]))
    estimands, _ = acc.snapshot()
    return {k: float(v) for k, v in estimands.items() if math.isfinite(float(v))}


CAR_HORIZON_S = 0.5  # prediction horizon for the rover residual, measured on truth time
ACTUATOR_STATES = ("delta", "duty")
SETTLE_STEPS = 120  # model steps to settle the actuator lags on a held command


def _forward_speed(prev: dict[str, Any], cur: dict[str, Any]) -> float | None:
    """Signed speed along the truth heading between two truth rows, or None across a gap."""
    dt = float(cur["t"]) - float(prev["t"])
    if dt <= 1e-4 or dt > 1.0:
        return None
    dx = float(cur["state"][0]) - float(prev["state"][0])
    dy = float(cur["state"][1]) - float(prev["state"][1])
    phi = float(prev["state"][2])
    return (dx * math.cos(phi) + dy * math.sin(phi)) / dt


def _car_horizon_residuals(
    inputs: list[dict[str, Any]],
    truth_rows: list[dict[str, Any]],
    car_model: Model,
    horizon_s: float,
) -> tuple[list[float], int]:
    """Position error after ``horizon_s`` of prediction from truth, and how many were possible.

    Each prediction starts at a truth row with the truth speed (finite difference to the next
    row) and the actuator lags settled on the command held at the start, runs the RC commands
    in model steps, and ends at the first truth row at least ``horizon_s`` later. A start is available when such an end row exists within 1.5 horizons.
    """
    t_truth = np.asarray([float(r["t"]) for r in truth_rows], float)
    t_in = np.asarray([float(r["t"]) for r in inputs], float)
    settled: dict[tuple[float, float], dict[str, float]] = {}

    def settled_actuators(cmd: tuple[float, float]) -> dict[str, float]:
        """Steer and duty lag states after holding ``cmd``; truth has no actuator states."""
        if cmd not in settled:
            warm = car_model.initial(preload=cmd)
            for _ in range(SETTLE_STEPS):
                warm = car_model.step(warm, cmd)
            settled[cmd] = {
                name: float(warm.values[car_model.base_index[name]])
                for name in ACTUATOR_STATES
                if name in car_model.base_index
            }
        return settled[cmd]

    residuals: list[float] = []
    available = 0
    for i in range(len(truth_rows) - 1):
        j = int(np.searchsorted(t_truth, t_truth[i] + horizon_s - 1e-9))
        if j >= len(truth_rows) or t_truth[j] - t_truth[i] > 1.5 * horizon_s:
            continue
        available += 1
        v0 = _forward_speed(truth_rows[i], truth_rows[i + 1])
        k0 = int(np.searchsorted(t_in, t_truth[i], side="right")) - 1
        if v0 is None or k0 < 0:
            continue
        s0, s1 = truth_rows[i]["state"], truth_rows[j]["state"]
        steps = max(1, round((t_truth[j] - t_truth[i]) / car_model.dt))
        cmd0 = (float(inputs[k0]["command"][0]), float(inputs[k0]["command"][1]))
        st = car_model.initial(
            preload=cmd0,
            X=float(s0[0]),
            Y=float(s0[1]),
            phi=float(s0[2]),
            v=v0,
            **settled_actuators(cmd0),
        )
        for n in range(steps):
            k = int(np.searchsorted(t_in, t_truth[i] + n * car_model.dt, side="right")) - 1
            st = car_model.step(
                st, (float(inputs[k]["command"][0]), float(inputs[k]["command"][1]))
            )
        residuals.append(
            math.hypot(float(st.values[0]) - float(s1[0]), float(st.values[1]) - float(s1[1]))
        )
    return residuals, available


def analyze_car(
    desc: dict[str, Any],
    inputs: list[dict[str, Any]],
    estimates: list[dict[str, Any]],
    truth_rows: list[dict[str, Any]],
    *,
    car_model: Model | None = None,
    horizon_s: float = CAR_HORIZON_S,
) -> dict[str, Any]:
    """Compute rover operating envelope and the prediction residual over a fixed horizon."""
    speeds: list[float] = []
    turn_rates: list[float] = []
    step_res_m: list[float] = []
    available = 0

    if len(truth_rows) >= 2:
        for prev, cur in itertools.pairwise(truth_rows):
            dt = float(cur["t"]) - float(prev["t"])
            if dt <= 1e-4 or dt > 1.0:
                continue
            dx = float(cur["state"][0]) - float(prev["state"][0])
            dy = float(cur["state"][1]) - float(prev["state"][1])
            dphi = math.remainder(float(cur["state"][2]) - float(prev["state"][2]), 2.0 * math.pi)
            speeds.append(math.hypot(dx, dy) / dt)
            turn_rates.append(abs(dphi) / dt)
    elif estimates:
        speeds = [abs(float(r["mean"][3])) for r in estimates if len(r.get("mean", [])) >= 4]

    if car_model is not None and inputs and len(truth_rows) >= 2:
        step_res_m, available = _car_horizon_residuals(inputs, truth_rows, car_model, horizon_s)

    metrics: dict[str, Any] = {
        "speed_mean_mps": _finite(float(np.mean(speeds))) if speeds else None,
        "speed_p95_mps": _finite(float(np.percentile(speeds, 95))) if speeds else None,
        "speed_max_mps": _finite(float(np.max(speeds))) if speeds else None,
        "turn_rate_p95_radps": _finite(float(np.percentile(turn_rates, 95)))
        if turn_rates
        else None,
        "kinematic_step_residual_mean_m": _finite(float(np.mean(step_res_m)))
        if step_res_m
        else None,
        "kinematic_step_residual_p95_m": (
            _finite(float(np.percentile(step_res_m, 95))) if step_res_m else None
        ),
        "kinematic_horizon_s": horizon_s,
        "n_step_residuals": len(step_res_m),
        "n_step_available": available,
    }
    return _base_stat(desc, metrics)


def analyze_camera(
    desc: dict[str, Any],
    inputs: list[dict[str, Any]],
    truth_rows: list[dict[str, Any]],
    *,
    geometry: CameraGeometry,
    layout_m: np.ndarray,
    beacon_height_m: float,
) -> dict[str, Any]:
    """Compute camera projection coverage and border-margin stats."""
    truth_by_t = {round(float(r["t"]), 6): r["state"] for r in truth_rows}
    w = float(geometry.width)
    h = float(geometry.height)
    total = 0
    in_frame = 0
    margins: list[float] = []

    for inp in inputs:
        st = truth_by_t.get(round(float(inp["t"]), 6))
        if st is None:
            continue
        cam_pos = np.asarray(inp["camera_position_m"], dtype=float)
        cam_rot = np.asarray(inp["camera_rotation_3x3"], dtype=float).reshape(3, 3)
        pred = predict_pixels(
            State(TRUTH_NAMES, np.asarray(st, dtype=float)),
            layout_m,
            cam_pos,
            cam_rot,
            geometry,
            beacon_height_m,
        )
        for i in range(len(layout_m)):
            total += 1
            if pred.in_image[i]:
                in_frame += 1
                u, v = float(pred.pixels[i, 0]), float(pred.pixels[i, 1])
                margins.append(min(u, w - u, v, h - v))

    metrics: dict[str, Any] = {
        "in_frame_fraction": float(in_frame / total) if total else None,
        "edge_margin_min_px": _finite(float(np.min(margins))) if margins else None,
        "edge_margin_p05_px": _finite(float(np.percentile(margins, 5))) if margins else None,
        "n_projections": total,
    }
    return _base_stat(desc, metrics)


def analyze_beacon(
    desc: dict[str, Any],
    observations: list[dict[str, Any]],
) -> dict[str, Any]:
    """Compute visible LED count stats."""
    n_leds = len(desc.get("params", {}).get("led_positions_body_m", {})) or 4
    counts = [len(obs.get("centroids") or []) for obs in observations]
    metrics: dict[str, Any] = {
        "visible_leds_mean": _finite(float(np.mean(counts))) if counts else None,
        "visible_leds_min": int(min(counts)) if counts else None,
        "visible_leds_max": int(max(counts)) if counts else None,
        "full_constellation_fraction": (
            float(sum(1 for c in counts if c >= n_leds) / len(counts)) if counts else None
        ),
        "n_frames": len(counts),
    }
    return {**_base_stat(desc, metrics), **fit_block(fit_beacon(observations, n_leds))}


def analyze_detector(  # noqa: PLR0913
    desc: dict[str, Any],
    inputs: list[dict[str, Any]],
    observations: list[dict[str, Any]],
    truth_rows: list[dict[str, Any]],
    *,
    geometry: CameraGeometry,
    layout_m: np.ndarray,
    beacon_height_m: float,
    noise_summary: dict[str, Any],
    run_stats: dict[str, float] | None = None,
) -> dict[str, Any]:
    """Compute centroid residual bias/spread/lag-1 correlation and detector run stats."""
    rs = run_stats or {}
    truth_by_t = {round(float(r["t"]), 6): r["state"] for r in truth_rows}
    frame_res: list[np.ndarray] = []
    for inp, obs in zip(inputs, observations, strict=False):
        st = truth_by_t.get(round(float(inp["t"]), 6))
        centroids = obs.get("centroids") or []
        led_ids = obs.get("led_ids") or []
        if st is None or not centroids or not led_ids:
            continue
        cam_pos = np.asarray(inp["camera_position_m"], dtype=float)
        cam_rot = np.asarray(inp["camera_rotation_3x3"], dtype=float).reshape(3, 3)
        pred = predict_pixels(
            State(TRUTH_NAMES, np.asarray(st, dtype=float)),
            layout_m,
            cam_pos,
            cam_rot,
            geometry,
            beacon_height_m,
        )
        rr = [
            np.asarray(c, dtype=float) - pred.pixels[int(lid)]
            for c, lid in zip(centroids, led_ids, strict=False)
            if 0 <= int(lid) < len(layout_m) and pred.in_front[int(lid)]
        ]
        if rr:
            frame_res.append(np.mean(rr, axis=0))

    bias_u = bias_v = lag1 = None
    if frame_res:
        arr = np.asarray(frame_res, dtype=float)
        bias_u = _finite(float(np.mean(arr[:, 0])))
        bias_v = _finite(float(np.mean(arr[:, 1])))
        if len(arr) > 5 and float(np.std(arr[:-1, 0])) > 1e-9 and float(np.std(arr[1:, 0])) > 1e-9:
            lag1 = _finite(float(np.corrcoef(arr[:-1, 0], arr[1:, 0])[0, 1]))

    metrics: dict[str, Any] = {
        "centroid_residual_std_px": _finite(noise_summary.get("centroid_std_px")),
        "centroid_residual_bias_u_px": bias_u,
        "centroid_residual_bias_v_px": bias_v,
        "centroid_residual_lag1_corr": lag1,
        "n_residuals": int(noise_summary.get("n_residuals", 0)),
        "centroid_jump_p95_px": _finite(rs.get("centroid_jump_p95_px")),
        "fraction_over_gate": _finite(rs.get("fraction_over_gate")),
        "pose_valid_fraction": _finite(rs.get("pose_valid_fraction")),
    }
    return _base_stat(desc, metrics)


def analyze_estimator(
    desc: dict[str, Any],
    metrics_summary: dict[str, Any],
    *,
    run_stats: dict[str, float] | None = None,
    locked_fraction: float | None = None,
    estimates: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Compute estimator consistency and track health stats, and fit the innovation scale."""
    rs = run_stats or {}
    n_steps = int(metrics_summary.get("n_steps", 0))
    n_updates = int(metrics_summary.get("n_updates", 0))
    metrics: dict[str, Any] = {
        "nees_fraction_inside": _finite(metrics_summary.get("nees_fraction_inside")),
        "nis_fraction_inside": _finite(metrics_summary.get("nis_fraction_inside")),
        "n_steps": n_steps,
        "n_updates": n_updates,
        "update_fraction": float(n_updates / n_steps) if n_steps else None,
        "lock_loss_count": _finite(rs.get("lock_loss_count")),
        "locked_fraction": _finite(locked_fraction),
    }
    return {**_base_stat(desc, metrics), **fit_block(fit_estimator(estimates or []))}


def analyze_quad(
    desc: dict[str, Any],
    inputs: list[dict[str, Any]],
    *,
    raw_truth_rows: list[dict[str, Any]] | None = None,
    run_stats: dict[str, float] | None = None,
) -> dict[str, Any]:
    """Compute quad attitude and altitude operating stats."""
    rs = run_stats or {}
    tilt_p95 = rs.get("tilt_p95_deg")
    pitch_p95 = rs.get("pitch_p95_deg")
    tilt_max = rs.get("tilt_max_deg")
    height_mean = rs.get("height_mean_m")

    if raw_truth_rows and (tilt_p95 is None or height_mean is None):
        tilts = []
        pitches = []
        heights = []
        for row in raw_truth_rows:
            quad = row["quad"]
            r = float(quad["roll_enu"])
            p = float(quad["pitch_enu"])
            y = math.pi / 2.0 - float(quad["yaw_ned"])
            rot = body_rotation(r, p, y)
            tilts.append(math.degrees(math.acos(max(-1.0, min(1.0, float(rot[2, 2]))))))
            pitches.append(abs(math.degrees(p)))
            heights.append(-float(quad["d"]))
        if tilts:
            tilt_p95 = float(np.percentile(tilts, 95))
            pitch_p95 = float(np.percentile(pitches, 95))
            tilt_max = float(np.max(tilts))
        if heights:
            height_mean = float(np.mean(heights))
    elif height_mean is None and inputs:
        zs = [float(i["camera_position_m"][2]) for i in inputs if "camera_position_m" in i]
        if zs:
            height_mean = float(np.mean(zs))

    metrics: dict[str, Any] = {
        "tilt_p95_deg": _finite(tilt_p95),
        "pitch_p95_deg": _finite(pitch_p95),
        "tilt_max_deg": _finite(tilt_max),
        "height_mean_m": _finite(height_mean),
    }
    return _base_stat(desc, metrics)


def analyze_follow(
    desc: dict[str, Any],
    *,
    tracking_rows: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Compute follow controller saturation and command magnitude stats."""
    rows = tracking_rows or []
    speeds = [
        math.hypot(float(r["command"][0]), float(r["command"][1]))
        for r in rows
        if "command" in r and len(r["command"]) >= 2
    ]
    metrics: dict[str, Any] = {
        "speed_cap_fraction": (
            float(sum(1 for r in rows if r.get("speed_capped")) / len(rows)) if rows else None
        ),
        "vertical_cap_fraction": (
            float(sum(1 for r in rows if r.get("vertical_capped")) / len(rows)) if rows else None
        ),
        "cmd_speed_mean_mps": _finite(float(np.mean(speeds))) if speeds else None,
        "cmd_speed_p95_mps": _finite(float(np.percentile(speeds, 95))) if speeds else None,
        "n_commands": len(rows),
    }
    return _base_stat(desc, metrics)


def analyze_rc_mapping(
    desc: dict[str, Any],
    inputs: list[dict[str, Any]],
) -> dict[str, Any]:
    """Compute RC command range and deadzone activity stats."""
    steers = [abs(float(r["command"][0])) for r in inputs if "command" in r]
    throttles = [abs(float(r["command"][1])) for r in inputs if "command" in r]
    dead = sum(1 for s, t in zip(steers, throttles, strict=True) if s <= 1e-9 and t <= 1e-9)
    metrics: dict[str, Any] = {
        "steer_abs_mean": _finite(float(np.mean(steers))) if steers else None,
        "steer_abs_max": _finite(float(np.max(steers))) if steers else None,
        "throttle_abs_mean": _finite(float(np.mean(throttles))) if throttles else None,
        "throttle_abs_max": _finite(float(np.max(throttles))) if throttles else None,
        "deadzone_fraction": float(dead / len(steers)) if steers else None,
        "n_steps": len(steers),
    }
    return _base_stat(desc, metrics)


def analyze_mission(
    estimates: list[dict[str, Any]],
    truth_rows: list[dict[str, Any]],
    *,
    run_id: str,
    run_meta: dict[str, Any] | None = None,
    tracking_stats: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Compute run-level mission/scenario stats independent of any single model."""
    truth_by_t = {round(float(r["t"]), 6): r["state"] for r in truth_rows}
    pos_sq: list[float] = []
    hdg_sq: list[float] = []
    for row in estimates:
        st = truth_by_t.get(round(float(row["t"]), 6))
        if st is None:
            continue
        sm = row["mean"]
        dx = float(sm[0]) - float(st[0])
        dy = float(sm[1]) - float(st[1])
        dphi = math.remainder(float(sm[2]) - float(st[2]), 2.0 * math.pi)
        pos_sq.append(dx * dx + dy * dy)
        hdg_sq.append(dphi * dphi)

    meta = run_meta or {}
    follow_rms = None
    if tracking_stats and isinstance(tracking_stats.get("horizontal_rms_m"), (int, float)):
        follow_rms = _finite(float(tracking_stats["horizontal_rms_m"]))

    return {
        "run_id": run_id,
        "scenario": {
            "path": meta.get("path"),
            "spawn": meta.get("spawn"),
            "completion_step": meta.get("stage", meta.get("step")),
        },
        "metrics": {
            "position_rmse_m": (_finite(math.sqrt(sum(pos_sq) / len(pos_sq))) if pos_sq else None),
            "heading_rmse_rad": (_finite(math.sqrt(sum(hdg_sq) / len(hdg_sq))) if hdg_sq else None),
            "follow_error_rms_m": follow_rms,
            "lock_acquired": meta.get("lock_acquired"),
            "locked_fraction": _finite(meta.get("locked_frac")),
            "rtf": _finite(meta.get("rtf")),
            "sim_span_s": _finite(meta.get("sim_span_s")),
            "wall_span_s": _finite(meta.get("wall_span_s")),
            "n_scored_steps": len(pos_sq),
        },
    }


def analyze_all(  # noqa: PLR0913
    descriptors: dict[str, dict[str, Any]],
    *,
    run_id: str,
    inputs: list[dict[str, Any]],
    observations: list[dict[str, Any]],
    estimates: list[dict[str, Any]],
    truth_rows: list[dict[str, Any]],
    noise_summary: dict[str, Any],
    metrics_summary: dict[str, Any],
    geometry: CameraGeometry,
    layout_m: np.ndarray,
    beacon_height_m: float,
    car_model: Model | None = None,
    bag_data: dict[str, Any] | None = None,
    raw_truth_rows: list[dict[str, Any]] | None = None,
    tracking_rows: list[dict[str, Any]] | None = None,
    tracking_stats: dict[str, Any] | None = None,
    run_meta: dict[str, Any] | None = None,
    max_workers: int | None = None,
) -> tuple[dict[str, dict[str, Any]], dict[str, Any]]:
    """Run all 8 per-model analyzers (thread-pooled) and the mission analyzer."""
    gate_px = float(descriptors["estimator"]["params"]["association"]["gate_px"])
    run_stats = _extract_run_stats(bag_data)
    if not run_stats:
        run_stats = _compute_run_stats_from_bag(bag_data, gate_px, raw_truth_rows=raw_truth_rows)

    locked_frac = None
    if run_meta and run_meta.get("locked_frac") is not None:
        locked_frac = float(run_meta["locked_frac"])
    elif bag_data and bag_data.get("track"):
        tracks = bag_data["track"]
        locked_frac = float(sum(1 for r in tracks if int(r["state"]) == 1) / len(tracks))

    model_stats = run_stage_pool(
        [
            (
                "car",
                lambda: analyze_car(
                    descriptors["car"], inputs, estimates, truth_rows, car_model=car_model
                ),
            ),
            (
                "camera",
                lambda: analyze_camera(
                    descriptors["camera"],
                    inputs,
                    truth_rows,
                    geometry=geometry,
                    layout_m=layout_m,
                    beacon_height_m=beacon_height_m,
                ),
            ),
            ("beacon", lambda: analyze_beacon(descriptors["beacon"], observations)),
            (
                "detector",
                lambda: analyze_detector(
                    descriptors["detector"],
                    inputs,
                    observations,
                    truth_rows,
                    geometry=geometry,
                    layout_m=layout_m,
                    beacon_height_m=beacon_height_m,
                    noise_summary=noise_summary,
                    run_stats=run_stats,
                ),
            ),
            (
                "estimator",
                lambda: analyze_estimator(
                    descriptors["estimator"],
                    metrics_summary,
                    run_stats=run_stats,
                    locked_fraction=locked_frac,
                    estimates=estimates,
                ),
            ),
            (
                "quad",
                lambda: analyze_quad(
                    descriptors["quad"],
                    inputs,
                    raw_truth_rows=raw_truth_rows,
                    run_stats=run_stats,
                ),
            ),
            (
                "follow",
                lambda: analyze_follow(descriptors["follow"], tracking_rows=tracking_rows),
            ),
            ("rc_mapping", lambda: analyze_rc_mapping(descriptors["rc_mapping"], inputs)),
        ],
        max_workers=max_workers,
    )
    mission_stats = analyze_mission(
        estimates,
        truth_rows,
        run_id=run_id,
        run_meta=run_meta,
        tracking_stats=tracking_stats,
    )
    return model_stats, mission_stats
