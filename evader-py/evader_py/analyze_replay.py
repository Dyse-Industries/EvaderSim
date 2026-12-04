#!/usr/bin/env python
"""Replay the filter or the position law on a bag record.

Both functions take the messages and the resolved parameters. Neither takes
truth. The caller joins truth afterwards.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

import numpy as np

from evader_py import consistency, follow, tracking
from evader_py.ekf import (
    Estimate,
    Innovation,
    apply,
    pixel_draft,
    pixel_innovation,
    predict,
    with_calibration,
)
from evader_py.geometry import CameraGeometry, body_rotation
from evader_py.measurement import NoMeasurement
from evader_py.process import KINEMATIC, RK2, Model
from evader_py.rc import RcChannel, manual_command
from evader_py.scenes import SIM_LED_LAYOUT_BODY, bore_camera, example_parameters

POSE_NAMES = ("X", "Y", "phi", "v")
NEES_NAMES = ("X", "Y", "phi")


def replay_consistency(data: dict, params: dict) -> dict:
    """The ``ugv_estimator`` loop on the bag's observations. Recorded odom is compared here."""
    geometry = _geometry(data.get("camera"))
    process = Model(example_parameters(), float(params["process_dt_s"]), KINEMATIC, RK2)
    rows, skipped, losses = _filter_rows(data, params, geometry, process)
    return {
        "rows": rows,
        "skipped_pose": skipped,
        "losses": losses,
        "geometry": geometry,
        "odom": _odom(rows, data),
        "cmd": data["cmd"],
    }


def replay_tracking(data: dict, params: dict) -> dict:
    """``follow_command`` on each car estimate and the quad pose interpolated from TF."""
    gains = _gains(params)
    rows = []
    samples = data["tf"]
    for car in data["odom"]:
        pose = _base_at(samples, car["t_ns"])
        if pose is None:
            continue
        previous = rows[-1]["given_position"] if rows else None
        previous_t = rows[-1]["t"] if rows else None
        quad = _quad_from_pose(pose, previous, previous_t, car["t_ns"] * 1e-9)
        estimate = follow.CarEstimate(
            car["xyz"][0], car["xyz"][1], car["yaw"], car.get("speed", math.nan)
        )
        command = follow.follow_command(estimate, quad, gains)
        setpoint = follow.viewing_setpoint(estimate, gains)
        rows.append(
            {
                "t": car["t_ns"] * 1e-9,
                "t_ns": car["t_ns"],
                "command": [command.vx, command.vy, command.vz, command.yaw_rate],
                "setpoint": [setpoint[0], setpoint[1], gains.height_m],
                "given_position": [quad.x, quad.y, quad.z],
                "given_yaw": quad.heading,
                "car": [estimate.x, estimate.y, estimate.heading, estimate.speed],
                "speed_capped": math.hypot(command.vx, command.vy) >= gains.v_max - 1e-9,
                "vertical_capped": abs(command.vz) >= gains.vz_max - 1e-9,
            }
        )
    return {"rows": rows, "gains": gains}


def join_consistency(record: dict, truth_rows: list[dict] | None) -> dict:
    """NEES and NIS where the truth times cover the replay. The rows themselves are unchanged."""
    summary = {"odom": record["odom"], "truth": None, "nees": None, "nis": None, "error": None}
    rows = record["rows"]
    if not rows or not truth_rows:
        return summary
    truth = _truth_table(truth_rows)
    t = np.array([row["t"] for row in rows], float)
    inside = (truth["t"][0] <= t) & (t <= truth["t"][-1])
    if not inside.any():
        return summary
    mean = np.vstack([row["mean"] for row in rows])
    truth_xyz = _columns(truth, t, inside, NEES_NAMES)
    error = np.vstack(
        [
            consistency.state_error(NEES_NAMES, mean[i, :3], truth_xyz[i])
            if inside[i]
            else [math.nan] * 3
            for i in range(len(rows))
        ]
    )
    nees = _nees(rows, truth_xyz, inside)
    nis = np.array([math.nan if row["nis"] is None else row["nis"] for row in rows], float)
    nis_dof = np.array([row["nis_dof"] for row in rows], float)
    summary["truth"] = _position_stats(error)
    summary["nees_value"] = nees
    summary["nees"] = consistency.summarize(
        nees.reshape(1, -1), np.full_like(nees, 3.0).reshape(1, -1)
    )
    summary["nis"] = consistency.summarize(nis.reshape(1, -1), nis_dof.reshape(1, -1))
    summary["error"] = error
    summary["inside"] = inside
    summary["truth_table"] = truth
    return summary


def join_tracking(record: dict, truth_rows: list[dict] | None) -> dict:
    """Plant error against the true viewing point, and the sign of the command the law saw."""
    rows = record["rows"]
    if not rows:
        return {"stats": None, "joined": []}
    truth = _truth_table(truth_rows) if truth_rows else None
    joined = [_tracking_row(row, truth, record["gains"]) for row in rows]
    covered = [row for row in joined if math.isfinite(row["plant_error"][0])]
    stats = tracking.summarize([covered]) if covered else None
    return {"stats": stats, "joined": joined}


def _filter_rows(
    data: dict, params: dict, geometry: CameraGeometry, process: Model
) -> tuple[list[dict], int, int]:
    lost_ns = round(float(params["lost_after_s"]) * 1e9)
    layout = np.asarray(SIM_LED_LAYOUT_BODY, float)
    run = _Run(None, 0, None, 0)
    rows: list[dict] = []
    skipped = 0
    for obs in data["obs"]:
        cam = _camera_at(data, obs["frame_id"], obs["t_ns"])
        if cam is None:
            skipped += 1
            continue
        rotation, translation, base = cam
        command = _command_at(data, params, obs["t_ns"])
        started = _advance(run, obs, rotation, translation, command, process, params, lost_ns)
        if run.estimate is None:
            continue
        draft = pixel_draft(
            run.estimate, layout, translation, rotation, geometry, float(params["beacon_height_m"])
        )
        innov = _update(run.estimate, obs, draft, float(params["gate_px"]), started)
        if innov is not None:
            run.estimate = apply(run.estimate, innov)
            run.last_fix = obs["t_ns"]
        rows.append(
            _filter_row(
                run.estimate, obs, started, innov, draft, (rotation, translation, base, command)
            )
        )
    return rows, skipped, run.losses


@dataclass
class _Run:
    """Bookkeeping the filter carries from one observation to the next."""

    estimate: Estimate | None
    t_ns: int
    last_fix: int | None
    losses: int


def _advance(
    run: _Run,
    obs: dict,
    rotation: np.ndarray,
    translation: np.ndarray,
    command: tuple[float, float],
    process: Model,
    params: dict,
    lost_ns: int,
) -> bool:
    """Predict up to this frame, or start from the detector fix. True when this frame starts a lock."""
    if (
        run.estimate is not None
        and run.last_fix is not None
        and obs["t_ns"] - run.last_fix > lost_ns
    ):
        run.estimate = None
        run.losses += 1
    if run.estimate is None:
        return _start(run, obs, rotation, translation, command, process, params)
    steps = round((obs["t_ns"] - run.t_ns) / round(process.dt * 1e9))
    if steps < 0:
        run.estimate = None
        return False
    for _ in range(steps):
        run.estimate = predict(run.estimate, command, process)
    run.t_ns = obs["t_ns"]
    return False


def _start(
    run: _Run,
    obs: dict,
    rotation: np.ndarray,
    translation: np.ndarray,
    command: tuple[float, float],
    process: Model,
    params: dict,
) -> bool:
    """Start a lock from the detector pose. False when this frame has no pose fix."""
    fix = _detector_fix(obs, rotation, translation) if obs["pose_valid"] else None
    if fix is None:
        run.estimate = None
        return False
    x, y, _, yaw = fix
    state = process.initial(preload=command, X=x, Y=y, phi=yaw)
    std = np.zeros(process.n)
    for name, scale in zip(POSE_NAMES, params["initial_std"], strict=True):
        std[process.names.index(name)] = scale
    run.estimate = with_calibration(Estimate(state.names, state.values, np.diag(std**2)))
    run.t_ns = obs["t_ns"]
    run.last_fix = obs["t_ns"]
    return True


def _update(
    estimate: Estimate, obs: dict, draft: object, gate_px: float, started: bool
) -> Innovation | None:
    if started or not obs["centroids"]:
        return None
    return pixel_innovation(estimate, np.asarray(obs["centroids"], float), draft, gate_px)


def _filter_row(
    estimate: Estimate,
    obs: dict,
    started: bool,
    innov: Innovation | None,
    draft: object,
    view: tuple,
) -> dict:
    rotation, translation, base, command = view
    index = [estimate.index(name) for name in POSE_NAMES]
    predicted_px = predicted_led = None
    if not isinstance(draft, NoMeasurement):
        predicted_px = np.asarray(draft.predicted_px, float).tolist()
        predicted_led = [int(led) for led in np.asarray(draft.led_index).tolist()]
    pairs = [] if innov is None else [[int(led), int(blob)] for led, blob in innov.pairs]
    return {
        "t": obs["t_ns"] * 1e-9,
        "t_ns": obs["t_ns"],
        "mean": estimate.mean[index].tolist(),
        "cov": estimate.covariance[np.ix_(index, index)].tolist(),
        "started": started,
        "nis": None if innov is None else consistency.nis(innov),
        "nis_dof": 0 if innov is None else int(innov.residual.size),
        "pairs": pairs,
        "predicted_px": predicted_px,
        "predicted_led": predicted_led,
        "measured_px": None
        if not obs["centroids"]
        else np.asarray(obs["centroids"], float).tolist(),
        "led_ids": [int(led) for led in obs["led_ids"]],
        "camera_position": [float(v) for v in translation],
        "camera_rotation": np.asarray(rotation, float).tolist(),
        "base_position": [float(v) for v in base],
        "command": [float(command[0]), float(command[1])],
    }


def _odom(rows: list[dict], data: dict) -> dict:
    published = {row["t_ns"]: row for row in data["odom"]}
    dpos, dyaw = [], []
    for row in rows:
        other = published.get(row["t_ns"])
        if other is None:
            continue
        dpos.append(math.hypot(row["mean"][0] - other["xyz"][0], row["mean"][1] - other["xyz"][1]))
        dyaw.append(abs(math.remainder(row["mean"][2] - other["yaw"], 2.0 * math.pi)))
    return {
        "matched": len(dpos),
        "published": len(data["odom"]),
        "median_m": float(np.median(dpos)) if dpos else None,
        "median_yaw_rad": float(np.median(dyaw)) if dyaw else None,
    }


def _nees(rows: list[dict], truth_xyz: np.ndarray, inside: np.ndarray) -> np.ndarray:
    values = np.full(len(rows), np.nan)
    for i, row in enumerate(rows):
        if not inside[i]:
            continue
        try:
            values[i] = consistency.nees(
                POSE_NAMES, row["mean"], row["cov"], NEES_NAMES, truth_xyz[i], NEES_NAMES
            )
        except np.linalg.LinAlgError:
            values[i] = math.nan
    return values


def _tracking_row(row: dict, truth: dict | None, gains: follow.FollowGains) -> dict:
    seen = np.asarray(row["setpoint"], float) - np.asarray(row["given_position"], float)
    command = np.asarray(row["command"], float)
    plant = [math.nan, math.nan, math.nan]
    if truth is not None and truth["t"][0] <= row["t"] <= truth["t"][-1]:
        car = follow.CarEstimate(
            float(_at(truth, row["t"], "X")),
            float(_at(truth, row["t"], "Y")),
            float(_at(truth, row["t"], "phi")),
        )
        aim = follow.viewing_setpoint(car, gains)
        iris = [
            float(_at(truth, row["t"], "iris_e")),
            float(_at(truth, row["t"], "iris_n")),
            float(_at(truth, row["t"], "quad_z")),
        ]
        plant = [aim[0] - iris[0], aim[1] - iris[1], gains.height_m - iris[2]]
    return {
        "plant_error": plant,
        "toward_horizontal": tracking.toward(command[:2], seen[:2]),
        "toward_vertical": tracking.toward(command[2:3], seen[2:3]),
        "speed_capped": row["speed_capped"],
        "vertical_capped": row["vertical_capped"],
        "tilt_capped": False,
        "residual": [math.nan, math.nan, math.nan],
        "t": row["t"],
    }


def _gains(params: dict) -> follow.FollowGains:
    trail = params["follow.trail_m"]
    pairs = tuple((float(trail[i]), float(trail[i + 1])) for i in range(0, len(trail), 2))
    return follow.FollowGains(
        kp=float(params["follow.kp"]),
        kff=float(params["follow.kff"]),
        kz=float(params["follow.kz"]),
        height_m=float(params["follow.height_m"]),
        v_max=float(params["follow.v_max"]),
        vz_max=float(params["follow.vz_max"]),
        k_yaw=float(params["follow.k_yaw"]),
        yaw_rate_max=float(params["follow.yaw_rate_max"]),
        trail=pairs,
    )


def _quad_from_pose(
    pose: tuple, previous: list[float] | None, previous_t: float | None, t: float
) -> follow.QuadState:
    xyz, yaw = pose
    if previous is None or previous_t is None or t == previous_t:
        velocity = (0.0, 0.0)
    else:
        dt = t - previous_t
        velocity = ((xyz[0] - previous[0]) / dt, (xyz[1] - previous[1]) / dt)
    return follow.QuadState(xyz[0], xyz[1], xyz[2], yaw, velocity[0], velocity[1])


def _truth_table(rows: list[dict]) -> dict:
    ordered = sorted(rows, key=lambda row: row["sim_time"])
    return {
        "t": np.array([row["sim_time"] for row in ordered], float),
        "X": np.array([row["car"]["e"] for row in ordered], float),
        "Y": np.array([row["car"]["n"] for row in ordered], float),
        "phi": np.unwrap([math.pi / 2.0 - row["car"]["yaw_ned"] for row in ordered]),
        "quad_z": np.array([-row["iris"]["d"] for row in ordered], float),
        "iris_e": np.array([row["iris"]["e"] for row in ordered], float),
        "iris_n": np.array([row["iris"]["n"] for row in ordered], float),
        "roll": np.unwrap([row["iris"]["roll_enu"] for row in ordered]),
        "pitch": np.unwrap([row["iris"]["pitch_enu"] for row in ordered]),
        "yaw_enu": np.unwrap([math.pi / 2.0 - row["iris"]["yaw_ned"] for row in ordered]),
    }


def _at(truth: dict, t: float, name: str) -> float:
    return float(np.interp(t, truth["t"], truth[name]))


def _columns(truth: dict, t: np.ndarray, inside: np.ndarray, names: tuple[str, ...]) -> np.ndarray:
    return np.column_stack(
        [np.where(inside, np.interp(t, truth["t"], truth[name]), np.nan) for name in names]
    )


def _position_stats(error: np.ndarray) -> dict:
    pos = np.hypot(error[:, 0], error[:, 1])
    finite = np.isfinite(pos)
    if not finite.any():
        return None
    return {
        "position_median_m": float(np.nanmedian(pos)),
        "position_rms_m": float(np.sqrt(np.nanmean(pos**2))),
        "heading_rms_rad": float(np.sqrt(np.nanmean(error[:, 2] ** 2))),
    }


def _geometry(camera: dict | None) -> CameraGeometry:
    if camera is None:
        nominal = bore_camera()
        return replace(nominal, source="bore_camera(); the bag has no CameraInfo")
    return replace(
        bore_camera(),
        width=int(camera["width"]),
        height=int(camera["height"]),
        f_px=float(camera["fx"]),
        cx=float(camera["cx"]),
        cy=float(camera["cy"]),
        dist=None,
        source=f"CameraInfo {camera['frame_id']}",
    )


def _camera_at(
    data: dict, frame_id: str, t_ns: int
) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
    chain = []
    frame = frame_id
    seen: set[str] = set()
    while frame in data["static"] and frame not in seen:
        seen.add(frame)
        hop = data["static"][frame]
        chain.append(hop)
        frame = hop["parent"]
    if frame != "uav/base_link":
        return None
    base_pose = _base_at(data["tf"], t_ns)
    if base_pose is None:
        return None
    translation = np.array(base_pose[0], float)
    rotation = _quat_matrix(*_quat_at(data["tf"], t_ns))
    base = translation.copy()
    for hop in reversed(chain):
        hop_r = _quat_matrix(*hop["quat"])
        translation = rotation @ np.array(hop["xyz"], float) + translation
        rotation = rotation @ hop_r
    return rotation, translation, base


def _base_at(samples: list[dict], t_ns: int) -> tuple[list[float], float] | None:
    if not samples or t_ns < samples[0]["t_ns"] or t_ns > samples[-1]["t_ns"]:
        return None
    quat = _quat_at(samples, t_ns)
    times = [row["t_ns"] for row in samples]
    index = int(np.searchsorted(times, t_ns, side="right")) - 1
    left = samples[index]
    if left["t_ns"] == t_ns or index + 1 == len(samples):
        translation = left["xyz"]
    else:
        right = samples[index + 1]
        fraction = (t_ns - left["t_ns"]) / (right["t_ns"] - left["t_ns"])
        translation = [
            (1.0 - fraction) * left["xyz"][i] + fraction * right["xyz"][i] for i in range(3)
        ]
    return translation, _yaw(*quat)


def _quat_at(samples: list[dict], t_ns: int) -> list[float]:
    times = [row["t_ns"] for row in samples]
    index = int(np.searchsorted(times, t_ns, side="right")) - 1
    left = samples[index]
    if left["t_ns"] == t_ns or index + 1 == len(samples):
        return left["quat"]
    right = samples[index + 1]
    fraction = (t_ns - left["t_ns"]) / (right["t_ns"] - left["t_ns"])
    return _slerp(left["quat"], right["quat"], fraction)


def _command_at(data: dict, params: dict, t_ns: int) -> tuple[float, float]:
    channels = None
    for row in data["rc"]:
        if row["t_ns"] > t_ns:
            break
        channels = row["channels"]
    steer_ch = int(params["steer_channel"])
    throttle_ch = int(params["throttle_channel"])
    if channels is None or len(channels) < max(steer_ch, throttle_ch):
        return (0.0, 0.0)
    steer = RcChannel(*[int(v) for v in params["steer_rc"]])
    throttle = RcChannel(*[int(v) for v in params["throttle_rc"]])
    return manual_command(
        channels[steer_ch - 1],
        channels[throttle_ch - 1],
        steer,
        throttle,
        bool(params["steering_reversed_when_reversing"]),
    )


def _detector_fix(
    obs: dict, rotation: np.ndarray, translation: np.ndarray
) -> tuple[float, float, float, float] | None:
    body = _quat_matrix(*obs["pose_quat"])
    point = rotation @ np.array(obs["pose_xyz"], float) + translation
    axis = rotation @ body[:, 0]
    return (
        float(point[0]),
        float(point[1]),
        float(point[2]),
        math.atan2(float(axis[1]), float(axis[0])),
    )


def _quat_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def _slerp(q0: list[float], q1: list[float], fraction: float) -> list[float]:
    a = np.asarray(q0, float)
    b = np.asarray(q1, float)
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    dot = float(np.dot(a, b))
    if dot < 0.0:
        b = -b
        dot = -dot
    if dot > 0.9995:
        mixed = a + fraction * (b - a)
        mixed = mixed / np.linalg.norm(mixed)
        return mixed.tolist()
    theta = math.acos(min(1.0, dot))
    mixed = (math.sin((1.0 - fraction) * theta) * a + math.sin(fraction * theta) * b) / math.sin(
        theta
    )
    return mixed.tolist()


def _yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def body_at(truth: dict, t: float) -> tuple[list[float], list[list[float]], float]:
    """Iris position, map-from-body rotation, and tilt at time ``t``. For the replay page."""
    roll, pitch, yaw = _at(truth, t, "roll"), _at(truth, t, "pitch"), _at(truth, t, "yaw_enu")
    rotation = body_rotation(roll, pitch, yaw)
    plant = [_at(truth, t, "iris_e"), _at(truth, t, "iris_n"), _at(truth, t, "quad_z")]
    tilt = math.acos(max(-1.0, min(1.0, float(rotation[2, 2]))))
    return plant, rotation.tolist(), tilt
