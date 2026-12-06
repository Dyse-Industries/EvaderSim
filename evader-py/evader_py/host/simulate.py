"""P3 — Monte Carlo simulation from pooled parameter distributions.

python -m evader_py.host.simulate REPLAY_DIR [REPLAY_DIR ...] --pool POOL_DIR --draws N [--seed INT] [--jobs N] --out DIR
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Any

import numpy as np

from evader_py.estimation.car_dynamics import State
from evader_py.estimation.measurement import MeasurementModel
from evader_py.estimation.model_checkpoints import (
    DEFAULT_ARCH,
    FilterSeeds,
    MeasurementSeeds,
    ProcessSeeds,
    Seeds,
    bringup_seeds,
    load_model,
)
from evader_py.host.pool import (
    INITIAL_STD_KEYS,
    POOL_NOISE_KEYS,
    POOL_PARAM_KEYS,
    PROCESS_NOISE_KEYS,
)

POSE_NAMES = ("X", "Y", "phi", "v")
TRUTH_NAMES = ("X", "Y", "phi")


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def _replay_id(replay_dir: Path) -> str:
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


def _simulate_replay(
    replay_dir: Path,
    sampled_params: dict[str, Any],
    centroid_std_px: float,
    replay_seed: int,
) -> list[dict[str, Any]]:
    base_params = json.loads((replay_dir / "params.json").read_text())
    inputs = _read_jsonl(replay_dir / "inputs.jsonl")
    observations = _read_jsonl(replay_dir / "observations.jsonl")
    truth_rows = _read_jsonl(replay_dir / "truth.jsonl")

    base_seeds = bringup_seeds()
    seeds = Seeds(
        arch=DEFAULT_ARCH,
        version="mc_draw",
        process=ProcessSeeds(dt_s=float(sampled_params["process_dt_s"])),
        measurement=MeasurementSeeds(
            beacon_height_m=float(sampled_params["beacon_height_m"]),
            gate_px=float(sampled_params["gate_px"]),
            sigma_c_px=float(sampled_params["cam_sigma_px"]),
            camera_intrinsics=base_params["camera_intrinsics"],
            led_positions_body_m=base_params["led_positions_body_m"],
        ),
        filter=FilterSeeds(
            initial_std=[float(v) for v in sampled_params["initial_std"]],
            lost_after_s=float(sampled_params["lost_after_s"]),
            process_noise_std={
                name: float(sampled_params["process_noise_std"][name])
                for name in ("X", "Y", "phi", "v")
            },
            pose_std=base_seeds.filter.pose_std,
        ),
        provenance={"replay_seed": replay_seed},
    )

    truth_by_t = {round(float(r["t"]), 6): r["state"] for r in truth_rows}
    meas = MeasurementModel(seeds.measurement)
    rng = np.random.default_rng(replay_seed)

    synth_obs: list[dict[str, Any]] = []
    for inp, obs in zip(inputs, observations, strict=True):
        t_state = truth_by_t.get(round(float(inp["t"]), 6))
        if t_state is None:
            synth_obs.append({"t": inp["t"], "centroids": [], "led_ids": []})
            continue
        cam_pos = np.asarray(inp["camera_position_m"], dtype=float)
        cam_rot = np.asarray(inp["camera_rotation_3x3"], dtype=float).reshape(3, 3)
        pred = meas.predict_pixels(
            State(TRUTH_NAMES, np.asarray(t_state, dtype=float)), cam_pos, cam_rot
        )
        centroids: list[list[float]] = []
        for lid in obs["led_ids"]:
            if 0 <= lid < len(meas.layout_m) and pred.in_front[lid]:
                uv = pred.pixels[lid] + rng.normal(0.0, centroid_std_px, size=2)
                centroids.append([float(uv[0]), float(uv[1])])
        synth_obs.append({"t": inp["t"], "centroids": centroids, "led_ids": obs["led_ids"]})

    model = load_model(DEFAULT_ARCH, seeds)
    return model.run(inputs, synth_obs, seeds, truth_rows=truth_rows, rng=rng)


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


def run_simulate(
    replay_dirs: list[Path],
    pool_dir: Path,
    draws: int,
    out_dir: Path,
    seed: int = 0,
    jobs: int | None = None,
) -> dict[str, Any]:
    """Run ``draws`` MC samples from ``pool_dir/distributions.json`` across ``replay_dirs``.

    Draws are independent and run in a process pool when ``jobs`` > 1 (default: one
    worker per CPU, capped by ``draws``). Output for a given ``seed`` and draw index
    is byte-identical regardless of ``jobs``.
    """
    if draws < 1:
        raise ValueError("draws must be >= 1")
    workers = _default_jobs(draws) if jobs is None else int(jobs)
    if workers < 1:
        raise ValueError("jobs must be >= 1")
    workers = min(workers, draws)

    distributions = json.loads((pool_dir / "distributions.json").read_text())
    out_dir.mkdir(parents=True, exist_ok=True)
    replay_ids = [_replay_id(rdir) for rdir in replay_dirs]
    replay_dir_strs = [str(r) for r in replay_dirs]

    (out_dir / "run.json").write_text(
        json.dumps(
            {
                "replay_dirs": replay_dir_strs,
                "pool_dir": str(pool_dir),
                "draws": draws,
                "seed": seed,
                "jobs": workers,
                "sample": "independent_from_distributions",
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
        "draws": draws,
        "seed": seed,
        "jobs": workers,
        "replays": replay_ids,
        "pool_dir": str(pool_dir),
    }
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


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
