"""P4 — Score MC draws against replay truth.

python -m evader_py.host.grade REPLAY_DIR [REPLAY_DIR ...] --mc MC_DIR --out DIR
"""

from __future__ import annotations

import argparse
import json
import math
from collections import defaultdict
from pathlib import Path
from typing import Any

import numpy as np

from evader_py.host.analyze.replay_folder_writer import series_file
from evader_py.host.pool import _version_key_of
from evader_py.host.simulate import _read_jsonl, _replay_id
from evader_py.host.stats import consistency

NEES_NAMES = ("X", "Y", "phi")
NEES_TARGET_FRACTION = 0.95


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


def _grade_cohort(
    replay_dirs: list[Path],
    mc_dir: Path,
    out_dir: Path,
    *,
    version_key: str,
) -> dict[str, Any]:
    replay_ids = [_replay_id(rdir) for rdir in replay_dirs]
    truths: dict[str, list[dict[str, Any]]] = {}
    for rdir, rid in zip(replay_dirs, replay_ids, strict=True):
        truths[rid] = _read_jsonl(series_file(rdir, "truth.jsonl"))

    draw_dirs = sorted(p for p in mc_dir.iterdir() if p.is_dir() and p.name.startswith("draw_"))
    if not draw_dirs:
        raise ValueError(f"no draw_* directories found in {mc_dir}")

    scored_draws: list[dict[str, Any]] = []
    for ddir in draw_dirs:
        draw_meta = json.loads((ddir / "draw.json").read_text())
        per_replay: dict[str, dict[str, float]] = {}
        for rid in replay_ids:
            sim_est = _read_jsonl(ddir / rid / "estimates.jsonl")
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

    scored_draws.sort(key=lambda row: row["mean_position_rmse_m"])
    verdict = {
        "version_key": version_key,
        "replays": replay_ids,
        "reference": "truth",
        "scored_draws": scored_draws,
    }
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "verdict.json").write_text(json.dumps(verdict, indent=2) + "\n")
    return verdict


def grade_mc(
    replay_dirs: list[Path],
    mc_dir: Path,
    out_dir: Path,
) -> dict[str, Any]:
    """Score every ``draw_*`` in ``mc_dir`` grouped strictly by ``version_key``."""
    valid_dirs = [rdir for rdir in replay_dirs if not (rdir / "quarantine.json").is_file()]
    if not valid_dirs:
        raise ValueError("no valid replay directories after quarantine filter")

    grouped: dict[str, list[Path]] = defaultdict(list)
    for rdir in valid_dirs:
        grouped[_version_key_of(rdir)].append(rdir)

    cohorts_file = mc_dir / "cohorts.json"
    if cohorts_file.is_file():
        mc_cohorts = json.loads(cohorts_file.read_text()).get("cohorts", {})
        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / "verdict.json").unlink(missing_ok=True)
        verdicts: dict[str, Any] = {}
        for vkey, vdirs in sorted(grouped.items()):
            if vkey not in mc_cohorts:
                raise ValueError(f"missing MC cohort for version_key {vkey!r}")
            raw_mc = Path(mc_cohorts[vkey]["mc_dir"])
            c_mc = raw_mc if raw_mc.is_absolute() else (mc_dir / raw_mc).resolve()
            verdicts[vkey] = _grade_cohort(vdirs, c_mc, out_dir / vkey, version_key=vkey)
        cohorts_out = {
            "cohorts": {
                vkey: {
                    "verdict_path": f"{vkey}/verdict.json",
                    "replays": v["replays"],
                    "top_draw": v["scored_draws"][0]["draw"],
                    "top_mean_position_rmse_m": v["scored_draws"][0]["mean_position_rmse_m"],
                }
                for vkey, v in verdicts.items()
            }
        }
        (out_dir / "cohorts.json").write_text(json.dumps(cohorts_out, indent=2) + "\n")
        return cohorts_out

    if len(grouped) > 1:
        raise ValueError(
            "cannot grade multiple version_keys against a single flat mc_dir; "
            "run simulate with version grouping first"
        )

    vkey, vdirs = next(iter(grouped.items()))
    (out_dir / "cohorts.json").unlink(missing_ok=True)
    return _grade_cohort(vdirs, mc_dir, out_dir, version_key=vkey)


def main(argv: list[str] | None = None) -> int:
    """CLI entry point for P4 grade."""
    parser = argparse.ArgumentParser(
        prog="python -m evader_py.host.grade",
        description="Score MC draws against replay truth across a cohort",
    )
    parser.add_argument("replay_dirs", nargs="+", type=Path, help="P1 replay_folder paths")
    parser.add_argument("--mc", required=True, type=Path, help="P3 mc_folder path")
    parser.add_argument("--out", required=True, type=Path, help="Output directory for verdict.json")
    args = parser.parse_args(argv)
    grade_mc(args.replay_dirs, args.mc, args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
