"""P3 — Monte Carlo simulation from pooled parameter distributions.

python -m evader_py.host.simulate REPLAY_DIR [REPLAY_DIR ...] --pool POOL_DIR --draws N [--seed INT] [--jobs N] --out DIR
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path
from typing import Any

import numpy as np

from evader_py.estimation.car_dynamics import KINEMATIC, RK2, Model, Parameters, State, load_car
from evader_py.estimation.defaults import bore_camera, example_parameters
from evader_py.estimation.ekf import Estimate, apply, pixel_innovation, predict, with_calibration
from evader_py.estimation.ekf_measurement import pixel_measurement, predict_pixels
from evader_py.geom.pinhole_frames import CameraGeometry, load_beacon, load_camera
from evader_py.host.analyze.replay_folder_writer import series_file
from evader_py.host.pool import (
    INITIAL_STD_KEYS,
    POOL_NOISE_KEYS,
    POOL_PARAM_KEYS,
    PROCESS_NOISE_KEYS,
    _version_key_of,
)
from evader_py.host.stats import consistency

POSE_NAMES = ("X", "Y", "phi", "v")
TRUTH_NAMES = ("X", "Y", "phi")


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def _replay_id(replay_dir: Path) -> str:
    manifest_path = replay_dir / "manifest.json"
    if manifest_path.is_file():
        rid = json.loads(manifest_path.read_text()).get("run_id")
        if rid:
            return str(rid)
    source_path = replay_dir / "source.json"
    if source_path.is_file():
        stamp = json.loads(source_path.read_text()).get("stamp")
        if stamp:
            return str(stamp)
    return replay_dir.name


def _replay_seed(draw_seed: int, replay_id: str) -> int:
    digest = hashlib.sha256(f"{draw_seed}:{replay_id}".encode()).digest()
    return int.from_bytes(digest[:8], "little")


def _pick(distributions: dict[str, Any], key: str, rng: np.random.Generator) -> float:
    vals = distributions[key]["samples"]
    return float(vals[int(rng.integers(0, len(vals)))])


def _sample_draw(
    distributions: dict[str, Any], draw_seed: int
) -> tuple[dict[str, Any], dict[str, float]]:
    rng = np.random.default_rng(draw_seed)
    params: dict[str, Any] = {}
    for key in POOL_PARAM_KEYS:
        params[key] = _pick(distributions, key, rng)
    init_std = [_pick(distributions, key, rng) for key in INITIAL_STD_KEYS]
    params["initial_std"] = init_std
    params["process_noise_std"] = {
        name: _pick(distributions, key, rng)
        for key, name in zip(PROCESS_NOISE_KEYS, ("X", "Y", "phi", "v"), strict=True)
    }

    noise: dict[str, float] = {}
    for key in POOL_NOISE_KEYS:
        noise[key] = _pick(distributions, key, rng)
    # Filter R is a searched parameter (cam_sigma_px); keep it in noise for draw.json.
    noise["cam_sigma_px"] = float(params["cam_sigma_px"])
    return params, noise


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


def _simulate_replay(  # noqa: PLR0915
    replay_dir: Path,
    sampled_params: dict[str, Any],
    centroid_std_px: float,
    replay_seed: int,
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
            float(st[0]) + float(rng.normal(0.0, init_std[0])),
            float(st[1]) + float(rng.normal(0.0, init_std[1])),
            float(st[2]) + float(rng.normal(0.0, init_std[2])),
        )
        for t_key, st in truth_by_t.items()
    }

    estimate: Estimate | None = None
    last_t: float | None = None
    last_fix_t: float | None = None
    out: list[dict[str, Any]] = []

    for inp, obs in zip(inputs, synth_obs, strict=True):
        t = float(inp["t"])
        command = (float(inp["command"][0]), float(inp["command"][1]))
        cam_pos = np.asarray(inp["camera_position_m"], dtype=float)
        cam_rot = np.asarray(inp["camera_rotation_3x3"], dtype=float).reshape(3, 3)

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
                led_ids = obs.get("led_ids")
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
    draw_seed = int(job["draw_seed"])
    width = int(job["width"])
    out_dir = Path(job["out_dir"])
    replay_dirs = [Path(p) for p in job["replay_dirs"]]
    replay_ids: list[str] = list(job["replay_ids"])
    distributions: dict[str, Any] = job["distributions"]

    sampled_params, sampled_noise = _sample_draw(distributions, draw_seed)
    draw_dir = out_dir / f"draw_{draw_index:0{width}d}"
    draw_dir.mkdir(parents=True, exist_ok=True)
    (draw_dir / "draw.json").write_text(
        json.dumps(
            {
                "seed": draw_seed,
                "params": sampled_params,
                "noise": sampled_noise,
            },
            indent=2,
        )
        + "\n"
    )
    for rdir, rid in zip(replay_dirs, replay_ids, strict=True):
        r_seed = _replay_seed(draw_seed, rid)
        rows = _simulate_replay(rdir, sampled_params, sampled_noise["centroid_std_px"], r_seed)
        r_out = draw_dir / rid
        r_out.mkdir(parents=True, exist_ok=True)
        with (r_out / "estimates.jsonl").open("w") as handle:
            for row in rows:
                handle.write(json.dumps(row) + "\n")


def _default_jobs(draws: int) -> int:
    return max(1, min(draws, os.cpu_count() or 1))


def _run_cohort_simulate(
    replay_dirs: list[Path],
    distributions: dict[str, Any],
    *,
    version_key: str,
    pool_source: str,
    draws: int,
    out_dir: Path,
    seed: int,
    workers: int,
) -> dict[str, Any]:
    out_dir.mkdir(parents=True, exist_ok=True)
    for stale in out_dir.glob("draw_*"):
        if stale.is_dir():
            shutil.rmtree(stale)
    replay_ids = [_replay_id(rdir) for rdir in replay_dirs]
    replay_dir_strs = [str(r) for r in replay_dirs]
    legacy_assumptions = {
        rid: _load_replay_models(rdir)[3] for rdir, rid in zip(replay_dirs, replay_ids, strict=True)
    }

    (out_dir / "run.json").write_text(
        json.dumps(
            {
                "version_key": version_key,
                "replay_dirs": replay_dir_strs,
                "pool_dir": pool_source,
                "draws": draws,
                "seed": seed,
                "jobs": workers,
                "sample": "independent_from_distributions",
                "legacy_assumptions": legacy_assumptions,
            },
            indent=2,
        )
        + "\n"
    )

    width = max(2, len(str(draws - 1)))
    draw_jobs = [
        {
            "draw_index": d,
            "draw_seed": seed + d,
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
        "version_key": version_key,
        "draws": draws,
        "seed": seed,
        "jobs": workers,
        "replays": replay_ids,
        "pool_dir": pool_source,
        "legacy_assumptions": legacy_assumptions,
    }
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def run_simulate(
    replay_dirs: list[Path],
    pool_dir: Path,
    draws: int,
    out_dir: Path,
    seed: int = 0,
    jobs: int | None = None,
) -> dict[str, Any]:
    """Run ``draws`` MC samples grouped strictly by ``version_key``.

    Single-version cohorts write directly into ``out_dir``; multi-version cohorts write
    ``out_dir/<version_key>/`` plus ``out_dir/cohorts.json`` and refuse to mix versions
    against a single flat ``distributions.json``.
    """
    if draws < 1:
        raise ValueError("draws must be >= 1")
    workers = _default_jobs(draws) if jobs is None else int(jobs)
    if workers < 1:
        raise ValueError("jobs must be >= 1")
    workers = min(workers, draws)

    valid_dirs = [rdir for rdir in replay_dirs if not (rdir / "quarantine.json").is_file()]
    if not valid_dirs:
        raise ValueError("no valid replay directories after quarantine filter")

    grouped: dict[str, list[Path]] = defaultdict(list)
    for rdir in valid_dirs:
        grouped[_version_key_of(rdir)].append(rdir)

    cohorts_file = pool_dir / "cohorts.json"
    cohorts_meta = (
        json.loads(cohorts_file.read_text()).get("cohorts", {}) if cohorts_file.is_file() else None
    )

    if len(grouped) == 1:
        vkey, vdirs = next(iter(grouped.items()))
        if cohorts_meta and vkey in cohorts_meta:
            raw_dist = Path(cohorts_meta[vkey]["distributions_path"])
            dist_path = raw_dist if raw_dist.is_absolute() else (pool_dir / raw_dist).resolve()
        else:
            dist_path = pool_dir / "distributions.json"
        distributions = json.loads(dist_path.read_text())
        (out_dir / "cohorts.json").unlink(missing_ok=True)
        return _run_cohort_simulate(
            vdirs,
            distributions,
            version_key=vkey,
            pool_source=os.path.relpath(dist_path.resolve(), out_dir.resolve()),
            draws=draws,
            out_dir=out_dir,
            seed=seed,
            workers=workers,
        )

    if not cohorts_meta:
        raise ValueError(
            "cannot simulate multiple version_keys against a single flat pool; "
            "run pool with version grouping first"
        )

    out_dir.mkdir(parents=True, exist_ok=True)
    for stale in out_dir.glob("draw_*"):
        if stale.is_dir():
            shutil.rmtree(stale)
    (out_dir / "run.json").unlink(missing_ok=True)
    (out_dir / "summary.json").unlink(missing_ok=True)

    cohort_summaries: dict[str, Any] = {}
    for vkey, vdirs in sorted(grouped.items()):
        if vkey not in cohorts_meta:
            raise ValueError(f"missing pooled distributions for version_key {vkey!r}")
        raw_dist = Path(cohorts_meta[vkey]["distributions_path"])
        dist_path = raw_dist if raw_dist.is_absolute() else (pool_dir / raw_dist).resolve()
        distributions = json.loads(dist_path.read_text())
        c_out = out_dir / vkey
        cohort_summaries[vkey] = _run_cohort_simulate(
            vdirs,
            distributions,
            version_key=vkey,
            pool_source=os.path.relpath(dist_path.resolve(), c_out.resolve()),
            draws=draws,
            out_dir=c_out,
            seed=seed,
            workers=workers,
        )

    cohorts_payload = {
        "cohorts": {vkey: {"mc_dir": vkey, **summary} for vkey, summary in cohort_summaries.items()}
    }
    (out_dir / "cohorts.json").write_text(json.dumps(cohorts_payload, indent=2) + "\n")
    return cohorts_payload


def main(argv: list[str] | None = None) -> int:
    """CLI entry point for P3 simulate."""
    parser = argparse.ArgumentParser(
        prog="python -m evader_py.host.simulate",
        description="Simulate MC draws from pooled distributions onto replay truth/inputs",
    )
    parser.add_argument("replay_dirs", nargs="+", type=Path, help="P1 replay_folder paths")
    parser.add_argument("--pool", required=True, type=Path, help="P2 pool directory")
    parser.add_argument("--draws", required=True, type=int, help="Number of MC draws")
    parser.add_argument("--seed", type=int, default=0, help="Base RNG seed (default: 0)")
    parser.add_argument(
        "--jobs",
        type=int,
        default=None,
        help="Parallel draw workers (default: min(draws, CPU count))",
    )
    parser.add_argument("--out", required=True, type=Path, help="Output MC directory")
    args = parser.parse_args(argv)
    run_simulate(
        args.replay_dirs,
        args.pool,
        args.draws,
        args.out,
        seed=args.seed,
        jobs=args.jobs,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
