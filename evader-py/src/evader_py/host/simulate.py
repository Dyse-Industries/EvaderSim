"""P3 — Monte Carlo simulation from pooled parameter distributions.

python -m evader_py.host.simulate REPLAY_DIR [REPLAY_DIR ...] --cohorts-out DIR --draws N [--seed INT] [--jobs N]
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

import numpy as np

from evader_py.estimation.car_dynamics import KINEMATIC, RK2, Model, Parameters, State, load_car
from evader_py.estimation.defaults import bore_camera, example_parameters
from evader_py.estimation.ekf import Estimate, apply, pixel_innovation, predict, with_calibration
from evader_py.estimation.ekf_measurement import pixel_measurement, predict_pixels
from evader_py.geom.pinhole_frames import CameraGeometry, load_beacon, load_camera, rodrigues
from evader_py.host.analyze.replay_folder_writer import series_file
from evader_py.host.pool import (
    INITIAL_STD_KEYS,
    POOL_NOISE_KEYS,
    POOL_PARAM_KEYS,
    PROCESS_NOISE_KEYS,
)
from evader_py.host.replay_io import group_by_cohort, read_jsonl, replay_id
from evader_py.host.stats import consistency

POSE_NAMES = ("X", "Y", "phi", "v")
TRUTH_NAMES = ("X", "Y", "phi")
WORLDS = ("ideal", "realistic")


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    """Compatibility wrapper; prefer ``evader_py.host.replay_io.read_jsonl``."""
    return read_jsonl(path)


def _replay_id(replay_dir: Path) -> str:
    """Compatibility wrapper; prefer ``evader_py.host.replay_io.replay_id``."""
    return replay_id(replay_dir)


def _replay_seed(base_seed: int, replay_id_value: str) -> int:
    """Noise seed for one replay: the same for every draw, so draws differ only in parameters."""
    digest = hashlib.sha256(f"{base_seed}:{replay_id_value}".encode()).digest()
    return int.from_bytes(digest[:8], "little")


def latin_hypercube(search: dict[str, list[float]], n: int, seed: int) -> list[dict[str, float]]:
    """``n`` points over the search candidates, one stratum per draw in every dimension.

    Each dimension's unit interval is cut into ``n`` strata; a random permutation assigns one
    stratum to each draw, and the point inside it picks a candidate by position.
    """
    rng = np.random.default_rng(seed)
    points: list[dict[str, float]] = [{} for _ in range(n)]
    for key in sorted(search):
        candidates = [float(v) for v in search[key]]
        strata = rng.permutation(n)
        u = (strata + rng.random(n)) / n
        for i in range(n):
            points[i][key] = candidates[min(int(u[i] * len(candidates)), len(candidates) - 1)]
    return points


def _draw_params(
    distributions: dict[str, Any], point: dict[str, float]
) -> tuple[dict[str, Any], dict[str, float]]:
    """Filter settings for one draw: configured values, then this draw's search point."""
    values = {**distributions["configured"], **point}
    params: dict[str, Any] = {key: float(values[key]) for key in POOL_PARAM_KEYS}
    params["initial_std"] = [float(values[key]) for key in INITIAL_STD_KEYS]
    params["process_noise_std"] = {
        name: float(values[key])
        for key, name in zip(PROCESS_NOISE_KEYS, ("X", "Y", "phi", "v"), strict=True)
    }
    # One centroid noise for every draw (the cohort's measured median), so the world is the
    # same across draws and only the filter settings change.
    noise = {key: float(distributions["measured"][key]["p50"]) for key in POOL_NOISE_KEYS}
    noise["cam_sigma_px"] = float(params["cam_sigma_px"])
    return params, noise


@dataclass(frozen=True)
class WorldNoise:
    """What the realistic world adds; all zero in the ideal world."""

    restart_std: tuple[float, float, float]  # X m, Y m, phi rad of a simulated pose fix
    attitude_bias_std_rad: float
    attitude_noise_rad: float
    position_noise_m: float
    use_led_ids: bool


def _world_noise(
    replay_dir: Path, world: str, init_std: list[float]
) -> tuple[WorldNoise, list[str]]:
    """The noise one replay's world adds, and the assumptions behind it."""
    if world == "ideal":
        return WorldNoise((init_std[0], init_std[1], init_std[2]), 0.0, 0.0, 0.0, True), []
    assumptions: list[str] = []
    det = _read_json_if(replay_dir / "stats" / "models" / "detector.json") or {}
    metrics = det.get("metrics") or {}
    if metrics.get("pose_error_std_m") is not None and metrics.get("pose_heading_std_rad"):
        pos = float(metrics["pose_error_std_m"])
        restart = (pos, pos, float(metrics["pose_heading_std_rad"]))
    else:
        restart = (init_std[0], init_std[1], init_std[2])
        assumptions.append("restart_noise_from_initial_std_detector_pose_error_unmeasured")
    quad = _read_json_if(replay_dir / "models" / "quad.json") or {}
    qn = quad.get("noise") or {}
    bias = float(qn.get("attitude_bias_std_rad", 0.0))
    att = float(qn.get("attitude_noise_rad", 0.0))
    pos_n = float(qn.get("position_noise_m", 0.0))
    if bias == att == pos_n == 0.0:
        assumptions.append("camera_pose_noise_zero_unmeasured")
    return WorldNoise(restart, bias, att, pos_n, use_led_ids=False), assumptions


def _read_json_if(path: Path) -> dict[str, Any] | None:
    return json.loads(path.read_text()) if path.is_file() else None


def _load_replay_models(
    replay_dir: Path,
) -> tuple[CameraGeometry, np.ndarray, Parameters, list[str]]:
    """Load camera, beacon, and car configs via their owning modules; list any legacy assumptions."""
    assumptions: list[str] = []
    legacy_params: dict[str, Any] | None = None

    def _legacy_params() -> dict[str, Any]:
        nonlocal legacy_params
        if legacy_params is None:
            legacy_params = json.loads((replay_dir / "params.json").read_text())
        return legacy_params

    cam_path = replay_dir / "models" / "camera.json"
    if cam_path.is_file():
        geometry, _ = load_camera(cam_path)
    else:
        intr = _legacy_params()["camera_intrinsics"]
        geometry = replace(
            bore_camera(),
            f_px=float(intr["fx"]),
            cx=float(intr["cx"]),
            cy=float(intr["cy"]),
            dist=None,
        )
        assumptions.append("legacy_camera_from_params_json")

    bcn_path = replay_dir / "models" / "beacon.json"
    if bcn_path.is_file():
        _, layout_m, _ = load_beacon(bcn_path)
    else:
        layout_m = np.asarray(_legacy_params()["led_positions_body_m"], dtype=float)
        assumptions.append("legacy_beacon_from_params_json")

    car_path = replay_dir / "models" / "car.json"
    if car_path.is_file():
        car_params, _, _ = load_car(car_path)
    else:
        car_params = example_parameters()
        assumptions.append("legacy_car_from_example_parameters")

    return geometry, layout_m, car_params, assumptions


def _filter_camera(
    world: WorldNoise, rng: np.random.Generator, n_frames: int
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Per-run attitude bias plus per-frame attitude and position noise on the camera pose."""
    bias = rng.normal(0.0, world.attitude_bias_std_rad, 3) if world.attitude_bias_std_rad else 0.0
    att = (
        rng.normal(0.0, world.attitude_noise_rad, (n_frames, 3))
        if world.attitude_noise_rad
        else np.zeros((n_frames, 3))
    )
    pos = (
        rng.normal(0.0, world.position_noise_m, (n_frames, 3))
        if world.position_noise_m
        else np.zeros((n_frames, 3))
    )
    return np.asarray(bias, float) * np.ones(3), att, pos


def _simulate_replay(  # noqa: PLR0915
    replay_dir: Path,
    sampled_params: dict[str, Any],
    centroid_std_px: float,
    replay_seed: int,
    world: WorldNoise | None = None,
) -> list[dict[str, Any]]:
    geometry, layout_m, car_params, _ = _load_replay_models(replay_dir)
    inputs = _read_jsonl(series_file(replay_dir, "inputs.jsonl"))
    observations = _read_jsonl(series_file(replay_dir, "observations.jsonl"))
    truth_rows = _read_jsonl(series_file(replay_dir, "truth.jsonl"))

    beacon_height_m = float(sampled_params["beacon_height_m"])
    gate_px = float(sampled_params["gate_px"])
    sigma_c_px = float(sampled_params["cam_sigma_px"])
    init_std = [float(v) for v in sampled_params["initial_std"]]
    lost_after_s = float(sampled_params["lost_after_s"])
    process_noise_std = {
        name: float(sampled_params["process_noise_std"][name]) for name in POSE_NAMES
    }
    process = Model(car_params, float(sampled_params["process_dt_s"]), KINEMATIC, RK2)

    truth_by_t = {round(float(r["t"]), 6): r["state"] for r in truth_rows}
    rng = np.random.default_rng(replay_seed)
    if world is None:
        world = WorldNoise((init_std[0], init_std[1], init_std[2]), 0.0, 0.0, 0.0, True)

    synth_obs: list[dict[str, Any]] = []
    for inp, obs in zip(inputs, observations, strict=True):
        t_state = truth_by_t.get(round(float(inp["t"]), 6))
        if t_state is None:
            synth_obs.append({"t": inp["t"], "centroids": [], "led_ids": []})
            continue
        cam_pos = np.asarray(inp["camera_position_m"], dtype=float)
        cam_rot = np.asarray(inp["camera_rotation_3x3"], dtype=float).reshape(3, 3)
        pred = predict_pixels(
            State(TRUTH_NAMES, np.asarray(t_state, dtype=float)),
            layout_m,
            cam_pos,
            cam_rot,
            geometry,
            beacon_height_m,
        )
        centroids: list[list[float]] = []
        for lid in obs["led_ids"]:
            if 0 <= lid < len(layout_m) and pred.in_front[lid]:
                uv = pred.pixels[lid] + rng.normal(0.0, centroid_std_px, size=2)
                centroids.append([float(uv[0]), float(uv[1])])
        synth_obs.append({"t": inp["t"], "centroids": centroids, "led_ids": obs["led_ids"]})

    start_poses = {
        t_key: (
            float(st[0]) + float(rng.normal(0.0, world.restart_std[0])),
            float(st[1]) + float(rng.normal(0.0, world.restart_std[1])),
            float(st[2]) + float(rng.normal(0.0, world.restart_std[2])),
        )
        for t_key, st in truth_by_t.items()
    }
    cam_bias, cam_att, cam_pos_noise = _filter_camera(world, rng, len(inputs))

    estimate: Estimate | None = None
    last_t: float | None = None
    last_fix_t: float | None = None
    out: list[dict[str, Any]] = []

    for frame, (inp, obs) in enumerate(zip(inputs, synth_obs, strict=True)):
        t = float(inp["t"])
        command = (float(inp["command"][0]), float(inp["command"][1]))
        # The filter sees the camera pose the quad reports; pixels came from the true pose.
        cam_pos = np.asarray(inp["camera_position_m"], dtype=float) + cam_pos_noise[frame]
        cam_rot = rodrigues(cam_bias + cam_att[frame]) @ np.asarray(
            inp["camera_rotation_3x3"], dtype=float
        ).reshape(3, 3)

        if estimate is not None and last_fix_t is not None and (t - last_fix_t) > lost_after_s:
            estimate = None

        innov = None
        if estimate is None:
            pose0 = start_poses.get(round(t, 6))
            if pose0 is None:
                continue
            x0, y0, phi0 = pose0
            state0 = process.initial(preload=command, X=x0, Y=y0, phi=phi0)
            std_vec = np.zeros(process.n)
            for name, scale in zip(POSE_NAMES, init_std, strict=True):
                std_vec[process.names.index(name)] = scale
            estimate = with_calibration(Estimate(state0.names, state0.values, np.diag(std_vec**2)))
            last_t = t
            last_fix_t = t
        else:
            steps = max(0, round((t - last_t) / process.dt)) if last_t is not None else 0
            for _ in range(steps):
                estimate = predict(estimate, command, process, process_noise_std=process_noise_std)
            last_t = t

            centroids_list = obs.get("centroids") or []
            if centroids_list:
                draft = pixel_measurement(
                    State(estimate.names, estimate.mean),
                    layout_m,
                    cam_pos,
                    cam_rot,
                    geometry,
                    beacon_height_m,
                    sigma_c_px,
                )
                led_ids = obs.get("led_ids") if world.use_led_ids else None
                innov = pixel_innovation(
                    estimate,
                    np.asarray(centroids_list, dtype=float),
                    draft,
                    gate_px,
                    led_ids=led_ids if led_ids else None,
                )
                if innov is not None:
                    estimate = apply(estimate, innov)
                    last_fix_t = t

        idx = [estimate.index(name) for name in POSE_NAMES]
        out.append(
            {
                "t": t,
                "names": list(POSE_NAMES),
                "mean": estimate.mean[idx].tolist(),
                "covariance": estimate.covariance[np.ix_(idx, idx)].reshape(16).tolist(),
                "pairs": (
                    [] if innov is None else [[int(led), int(blob)] for led, blob in innov.pairs]
                ),
                "nis": None if innov is None else float(consistency.nis(innov)),
                "nis_dof": 0 if innov is None else int(innov.residual.size),
            }
        )
    return out


def _execute_draw(job: dict[str, Any]) -> None:
    """Run one MC draw and write ``draw_XX/`` under ``out_dir`` (process-pool worker)."""
    draw_index = int(job["draw_index"])
    base_seed = int(job["base_seed"])
    width = int(job["width"])
    out_dir = Path(job["out_dir"])
    replay_dirs = [Path(p) for p in job["replay_dirs"]]
    replay_ids: list[str] = list(job["replay_ids"])
    distributions: dict[str, Any] = job["distributions"]
    world = str(job["world"])

    sampled_params, sampled_noise = _draw_params(distributions, job["point"])
    draw_dir = out_dir / f"draw_{draw_index:0{width}d}"
    draw_dir.mkdir(parents=True, exist_ok=True)
    (draw_dir / "draw.json").write_text(
        json.dumps(
            {
                "point": job["point"],
                "params": sampled_params,
                "noise": sampled_noise,
                "world": world,
            },
            indent=2,
        )
        + "\n"
    )
    for rdir, rid in zip(replay_dirs, replay_ids, strict=True):
        world_noise, _ = _world_noise(rdir, world, sampled_params["initial_std"])
        rows = _simulate_replay(
            rdir,
            sampled_params,
            sampled_noise["centroid_std_px"],
            _replay_seed(base_seed, rid),
            world_noise,
        )
        r_out = draw_dir / rid
        r_out.mkdir(parents=True, exist_ok=True)
        with (r_out / "estimates.jsonl").open("w") as handle:
            for row in rows:
                handle.write(json.dumps(row) + "\n")


def _default_jobs(draws: int) -> int:
    return max(1, min(draws, os.cpu_count() or 1))


def _run_cohort_simulate(  # noqa: PLR0913
    replay_dirs: list[Path],
    distributions: dict[str, Any],
    *,
    cohort_id: str,
    pool_source: str,
    draws: int,
    out_dir: Path,
    seed: int,
    workers: int,
    world: str,
) -> dict[str, Any]:
    out_dir.mkdir(parents=True, exist_ok=True)
    for stale in out_dir.glob("draw_*"):
        if stale.is_dir():
            shutil.rmtree(stale)
    replay_ids = [_replay_id(rdir) for rdir in replay_dirs]
    replay_dir_strs = [str(r) for r in replay_dirs]
    init_std = [float(distributions["configured"][key]) for key in INITIAL_STD_KEYS]
    assumptions = {
        rid: _load_replay_models(rdir)[3] + _world_noise(rdir, world, init_std)[1]
        for rdir, rid in zip(replay_dirs, replay_ids, strict=True)
    }
    points = latin_hypercube(distributions["search"], draws, seed)

    (out_dir / "run.json").write_text(
        json.dumps(
            {
                "cohort_id": cohort_id,
                "replay_dirs": replay_dir_strs,
                "pool_dir": pool_source,
                "draws": draws,
                "seed": seed,
                "jobs": workers,
                "world": world,
                "sample": "latin_hypercube",
                "noise_seed": "per replay, shared by every draw",
                "points": points,
                "legacy_assumptions": assumptions,
            },
            indent=2,
        )
        + "\n"
    )

    width = max(2, len(str(draws - 1)))
    draw_jobs = [
        {
            "draw_index": d,
            "base_seed": seed,
            "point": points[d],
            "world": world,
            "width": width,
            "out_dir": str(out_dir),
            "replay_dirs": replay_dir_strs,
            "replay_ids": replay_ids,
            "distributions": distributions,
        }
        for d in range(draws)
    ]

    if workers == 1:
        for job in draw_jobs:
            _execute_draw(job)
    else:
        with ProcessPoolExecutor(max_workers=workers) as executor:
            list(executor.map(_execute_draw, draw_jobs))

    summary = {
        "cohort_id": cohort_id,
        "draws": draws,
        "seed": seed,
        "jobs": workers,
        "world": world,
        "replays": replay_ids,
        "pool_dir": pool_source,
        "legacy_assumptions": assumptions,
    }
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def run_simulate(
    replay_dirs: list[Path],
    cohorts_dir: Path,
    draws: int,
    seed: int = 0,
    jobs: int | None = None,
    world: str = "ideal",
) -> dict[str, Any]:
    """Run ``draws`` MC samples into ``cohorts_dir/<cohort_id>/mc/`` for each cohort."""
    if draws < 1:
        raise ValueError("draws must be >= 1")
    if world not in WORLDS:
        raise ValueError(f"world must be one of {WORLDS}")
    workers = _default_jobs(draws) if jobs is None else int(jobs)
    if workers < 1:
        raise ValueError("jobs must be >= 1")
    workers = min(workers, draws)

    valid_dirs = [rdir for rdir in replay_dirs if not (rdir / "quarantine.json").is_file()]
    if not valid_dirs:
        raise ValueError("no valid replay directories after quarantine filter")

    grouped = group_by_cohort(valid_dirs)
    summaries: dict[str, Any] = {}
    for cid, vdirs in grouped.items():
        dist_path = cohorts_dir / cid / "distributions.json"
        if not dist_path.is_file():
            raise ValueError(f"missing pooled distributions for cohort_id {cid!r} at {dist_path}")
        distributions = json.loads(dist_path.read_text())
        mc_out = cohorts_dir / cid / "mc"
        summaries[cid] = _run_cohort_simulate(
            vdirs,
            distributions,
            cohort_id=cid,
            pool_source=os.path.relpath(dist_path.resolve(), mc_out.resolve()),
            draws=draws,
            out_dir=mc_out,
            seed=seed,
            workers=workers,
            world=world,
        )
    return {"cohorts": summaries}


def main(argv: list[str] | None = None) -> int:
    """CLI entry point for P3 simulate."""
    parser = argparse.ArgumentParser(
        prog="python -m evader_py.host.simulate",
        description="Simulate MC draws from pooled distributions onto replay truth/inputs",
    )
    parser.add_argument("replay_dirs", nargs="+", type=Path, help="P1 replay_folder paths")
    parser.add_argument(
        "--cohorts-out",
        required=True,
        type=Path,
        help="Cohorts root (reads <id>/distributions.json, writes <id>/mc/)",
    )
    parser.add_argument(
        "--draws", required=True, type=int, help="Number of MC draws (Latin hypercube points)"
    )
    parser.add_argument(
        "--world",
        choices=WORLDS,
        default="ideal",
        help="ideal: truth restarts, recorded LED ids, exact camera pose; realistic: none of those",
    )
    parser.add_argument("--seed", type=int, default=0, help="Base RNG seed (default: 0)")
    parser.add_argument(
        "--jobs",
        type=int,
        default=None,
        help="Parallel draw workers (default: min(draws, CPU count))",
    )
    args = parser.parse_args(argv)
    run_simulate(
        args.replay_dirs,
        args.cohorts_out,
        args.draws,
        seed=args.seed,
        jobs=args.jobs,
        world=args.world,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
