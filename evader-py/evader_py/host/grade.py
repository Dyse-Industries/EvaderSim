"""P4 — Score MC draws against the replay cohort.

python -m evader_py.host.grade REPLAY_DIR [REPLAY_DIR ...] --mc MC_DIR --out DIR
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

from evader_py.host.simulate import _read_jsonl, _replay_id
from evader_py.host.stats import consistency


def _nis_fraction_inside(rows: list[dict[str, Any]]) -> float:
    nis = np.array(
        [math.nan if r.get("nis") is None else float(r["nis"]) for r in rows], dtype=float
    )
    dof = np.array([float(r.get("nis_dof", 0)) for r in rows], dtype=float)
    if nis.size == 0:
        return 0.0
    frac = float(consistency.summarize(nis.reshape(1, -1), dof.reshape(1, -1))["fraction_inside"])
    return frac if math.isfinite(frac) else 0.0


def _score_pair(
    bag_est: list[dict[str, Any]],
    sim_est: list[dict[str, Any]],
    bag_nis_frac: float | None = None,
) -> dict[str, float]:
    bag_by_t = {round(float(r["t"]), 6): r for r in bag_est}
    sim_by_t = {round(float(r["t"]), 6): r for r in sim_est}
    shared = sorted(set(bag_by_t) & set(sim_by_t))
    if not shared:
        raise ValueError("no shared timestamps between replay and simulated estimates")

    pos_sq: list[float] = []
    hdg_sq: list[float] = []
    for t_key in shared:
        bm = bag_by_t[t_key]["mean"]
        sm = sim_by_t[t_key]["mean"]
        dx = float(sm[0]) - float(bm[0])
        dy = float(sm[1]) - float(bm[1])
        dphi = math.remainder(float(sm[2]) - float(bm[2]), 2.0 * math.pi)
        pos_sq.append(dx * dx + dy * dy)
        hdg_sq.append(dphi * dphi)

    sim_nis_frac = _nis_fraction_inside(sim_est)
    ref_nis_frac = _nis_fraction_inside(bag_est) if bag_nis_frac is None else bag_nis_frac

    return {
        "position_rmse_m": float(math.sqrt(sum(pos_sq) / len(pos_sq))),
        "heading_rmse_rad": float(math.sqrt(sum(hdg_sq) / len(hdg_sq))),
        "nis_fraction_delta": float(abs(sim_nis_frac - ref_nis_frac)),
    }


def grade_mc(
    replay_dirs: list[Path],
    mc_dir: Path,
    out_dir: Path,
) -> dict[str, Any]:
    """Score every ``draw_*`` in ``mc_dir`` across ``replay_dirs`` and write ``verdict.json``."""
    replay_ids = [_replay_id(rdir) for rdir in replay_dirs]
    bag_estimates: dict[str, list[dict[str, Any]]] = {}
    bag_nis_fracs: dict[str, float | None] = {}
    for rdir, rid in zip(replay_dirs, replay_ids, strict=True):
        bag_estimates[rid] = _read_jsonl(rdir / "estimates.jsonl")
        metrics_path = rdir / "metrics.json"
        if metrics_path.is_file():
            bag_nis_fracs[rid] = float(json.loads(metrics_path.read_text())["nis_fraction_inside"])
        else:
            bag_nis_fracs[rid] = None

    draw_dirs = sorted(p for p in mc_dir.iterdir() if p.is_dir() and p.name.startswith("draw_"))
    if not draw_dirs:
        raise ValueError(f"no draw_* directories found in {mc_dir}")

    scored_draws: list[dict[str, Any]] = []
    for ddir in draw_dirs:
        draw_meta = json.loads((ddir / "draw.json").read_text())
        per_replay: dict[str, dict[str, float]] = {}
        for rid in replay_ids:
            sim_est = _read_jsonl(ddir / rid / "estimates.jsonl")
            per_replay[rid] = _score_pair(bag_estimates[rid], sim_est, bag_nis_fracs[rid])

        pos_vals = [m["position_rmse_m"] for m in per_replay.values()]
        hdg_vals = [m["heading_rmse_rad"] for m in per_replay.values()]
        nis_vals = [m["nis_fraction_delta"] for m in per_replay.values()]
        scored_draws.append(
            {
                "draw": ddir.name,
                "mean_position_rmse_m": float(sum(pos_vals) / len(pos_vals)),
                "max_position_rmse_m": float(max(pos_vals)),
                "mean_heading_rmse_rad": float(sum(hdg_vals) / len(hdg_vals)),
                "mean_nis_fraction_delta": float(sum(nis_vals) / len(nis_vals)),
                "params": draw_meta["params"],
                "noise": draw_meta["noise"],
                "per_replay": per_replay,
            }
        )

    scored_draws.sort(key=lambda row: row["mean_position_rmse_m"])
    verdict = {
        "replays": replay_ids,
        "scored_draws": scored_draws,
    }
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "verdict.json").write_text(json.dumps(verdict, indent=2) + "\n")
    return verdict


def main(argv: list[str] | None = None) -> int:
    """CLI entry point for P4 grade."""
    parser = argparse.ArgumentParser(
        prog="python -m evader_py.host.grade",
        description="Score MC draws against replay estimates across a cohort",
    )
    parser.add_argument("replay_dirs", nargs="+", type=Path, help="P1 replay_folder paths")
    parser.add_argument("--mc", required=True, type=Path, help="P3 mc_folder path")
    parser.add_argument("--out", required=True, type=Path, help="Output directory for verdict.json")
    args = parser.parse_args(argv)
    grade_mc(args.replay_dirs, args.mc, args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
