"""P4 — Score MC draws against replay truth.

python -m evader_py.host.grade REPLAY_DIR [REPLAY_DIR ...] --cohorts-out DIR
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

from evader_py.host.analyze.replay_folder_writer import series_file
from evader_py.host.replay_io import group_by_cohort, read_jsonl, replay_id
from evader_py.host.stats import consistency

NEES_NAMES = ("X", "Y", "phi")
NEES_TARGET_FRACTION = 0.95
# Placeholder band (not derived yet): a draw is consistent when its mean NEES fraction inside
# the chi-square interval falls in this band around the 0.95 target.
NEES_BAND = (0.85, 0.99)
# Placeholder accuracy limits (Mr Scott, 2026-12-07): yours to set from the sizing work.
LIVE_POSITION_RMSE_LIMIT_M = 0.5  # the node's own /ugv/odom against truth, per run
SELECTED_DRAW_RMSE_LIMIT_M = 0.2  # the selected MC draw's mean position RMSE, per cohort


def _nees_fraction_inside(
    estimates: list[dict[str, Any]], truth_rows: list[dict[str, Any]]
) -> float:
    truth_by_t = {round(float(r["t"]), 6): r for r in truth_rows}
    values: list[float] = []
    dofs: list[float] = []
    for row in estimates:
        truth = truth_by_t.get(round(float(row["t"]), 6))
        if truth is None:
            continue
        mean = np.asarray(row["mean"], dtype=float)
        cov = np.asarray(row["covariance"], dtype=float).reshape(len(mean), len(mean))
        try:
            value = consistency.nees(
                row["names"],
                mean,
                cov,
                truth["names"],
                np.asarray(truth["state"], dtype=float),
                on=NEES_NAMES,
            )
        except (KeyError, ValueError):
            continue
        if math.isfinite(value):
            values.append(float(value))
            dofs.append(float(len(NEES_NAMES)))
    if not values:
        return 0.0
    frac = float(
        consistency.summarize(
            np.asarray(values, dtype=float).reshape(1, -1),
            np.asarray(dofs, dtype=float).reshape(1, -1),
        )["fraction_inside"]
    )
    return frac if math.isfinite(frac) else 0.0


def _score_against_truth(
    sim_est: list[dict[str, Any]],
    truth_rows: list[dict[str, Any]],
) -> dict[str, float]:
    truth_by_t = {round(float(r["t"]), 6): r["state"] for r in truth_rows}
    pos_sq: list[float] = []
    hdg_sq: list[float] = []
    for row in sim_est:
        state = truth_by_t.get(round(float(row["t"]), 6))
        if state is None:
            continue
        sm = row["mean"]
        dx = float(sm[0]) - float(state[0])
        dy = float(sm[1]) - float(state[1])
        dphi = math.remainder(float(sm[2]) - float(state[2]), 2.0 * math.pi)
        pos_sq.append(dx * dx + dy * dy)
        hdg_sq.append(dphi * dphi)

    if not pos_sq:
        raise ValueError("no shared timestamps between simulated estimates and truth")

    nees_frac = _nees_fraction_inside(sim_est, truth_rows)
    return {
        "position_rmse_m": float(math.sqrt(sum(pos_sq) / len(pos_sq))),
        "heading_rmse_rad": float(math.sqrt(sum(hdg_sq) / len(hdg_sq))),
        "nees_fraction_inside": nees_frac,
        "nees_fraction_delta": float(abs(nees_frac - NEES_TARGET_FRACTION)),
    }


def rank_draws(scored_draws: list[dict[str, Any]]) -> str:
    """Sort draws in place: NEES-consistent draws by position RMSE, then the rest by RMSE.

    Returns ``"in_band"`` when at least one draw's NEES fraction is inside ``NEES_BAND``,
    else ``"none_in_band"`` (the order is then plain RMSE).
    """
    lo, hi = NEES_BAND
    for row in scored_draws:
        row["nees_in_band"] = lo <= row["mean_nees_fraction_inside"] <= hi
    scored_draws.sort(key=lambda row: (not row["nees_in_band"], row["mean_position_rmse_m"]))
    return "in_band" if any(row["nees_in_band"] for row in scored_draws) else "none_in_band"


def _grade_cohort(
    replay_dirs: list[Path],
    mc_dir: Path,
    out_dir: Path,
    *,
    cohort_id: str,
) -> dict[str, Any]:
    replay_ids = [replay_id(rdir) for rdir in replay_dirs]
    truths: dict[str, list[dict[str, Any]]] = {}
    for rdir, rid in zip(replay_dirs, replay_ids, strict=True):
        truths[rid] = read_jsonl(series_file(rdir, "truth.jsonl"))

    draw_dirs = sorted(p for p in mc_dir.iterdir() if p.is_dir() and p.name.startswith("draw_"))
    if not draw_dirs:
        raise ValueError(f"no draw_* directories found in {mc_dir}")

    scored_draws: list[dict[str, Any]] = []
    for ddir in draw_dirs:
        draw_meta = json.loads((ddir / "draw.json").read_text())
        per_replay: dict[str, dict[str, float]] = {}
        for rid in replay_ids:
            sim_est = read_jsonl(ddir / rid / "estimates.jsonl")
            per_replay[rid] = _score_against_truth(sim_est, truths[rid])

        pos_vals = [m["position_rmse_m"] for m in per_replay.values()]
        hdg_vals = [m["heading_rmse_rad"] for m in per_replay.values()]
        nees_vals = [m["nees_fraction_inside"] for m in per_replay.values()]
        nees_delta = [m["nees_fraction_delta"] for m in per_replay.values()]
        scored_draws.append(
            {
                "draw": ddir.name,
                "mean_position_rmse_m": float(sum(pos_vals) / len(pos_vals)),
                "max_position_rmse_m": float(max(pos_vals)),
                "mean_heading_rmse_rad": float(sum(hdg_vals) / len(hdg_vals)),
                "mean_nees_fraction_inside": float(sum(nees_vals) / len(nees_vals)),
                "mean_nees_fraction_delta": float(sum(nees_delta) / len(nees_delta)),
                "params": draw_meta["params"],
                "noise": draw_meta["noise"],
                "per_replay": per_replay,
            }
        )

    consistency_flag = rank_draws(scored_draws)
    lo, hi = NEES_BAND
    verdict = {
        "cohort_id": cohort_id,
        "replays": replay_ids,
        "reference": "truth",
        "ranking": "position RMSE among draws with NEES fraction in band",
        "nees_band": {"low": lo, "high": hi, "target": NEES_TARGET_FRACTION, "placeholder": True},
        "consistency": consistency_flag,
        "selected_draw": scored_draws[0]["draw"],
        "scored_draws": scored_draws,
    }
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "verdict.json").write_text(json.dumps(verdict, indent=2) + "\n")
    return verdict


def grade_mc(
    replay_dirs: list[Path],
    cohorts_dir: Path,
) -> dict[str, Any]:
    """Score every cohort's ``mc/draw_*`` into ``cohorts_dir/<cohort_id>/grade/verdict.json``."""
    valid_dirs = [rdir for rdir in replay_dirs if not (rdir / "quarantine.json").is_file()]
    if not valid_dirs:
        raise ValueError("no valid replay directories after quarantine filter")

    grouped = group_by_cohort(valid_dirs)
    verdicts: dict[str, Any] = {}
    for cid, vdirs in grouped.items():
        mc_dir = cohorts_dir / cid / "mc"
        if not mc_dir.is_dir():
            raise ValueError(f"missing MC cohort for cohort_id {cid!r} at {mc_dir}")
        grade_out = cohorts_dir / cid / "grade"
        verdicts[cid] = _grade_cohort(vdirs, mc_dir, grade_out, cohort_id=cid)
    return {"cohorts": verdicts}


def main(argv: list[str] | None = None) -> int:
    """CLI entry point for P4 grade."""
    parser = argparse.ArgumentParser(
        prog="python -m evader_py.host.grade",
        description="Score MC draws against replay truth across cohorts",
    )
    parser.add_argument("replay_dirs", nargs="+", type=Path, help="P1 replay_folder paths")
    parser.add_argument(
        "--cohorts-out",
        required=True,
        type=Path,
        help="Cohorts root (reads <id>/mc/, writes <id>/grade/verdict.json)",
    )
    args = parser.parse_args(argv)
    grade_mc(args.replay_dirs, args.cohorts_out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
