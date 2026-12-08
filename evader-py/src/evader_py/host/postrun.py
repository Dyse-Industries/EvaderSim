"""Post-run orchestration: P1 analyze, then optional P2–P4 cohort scoring.

Default stages are P1 only. Cohort scoring (pool → simulate → grade) runs when
``stages`` includes ``p2``/``p3``/``p4`` or the shorthand ``p1-p4`` / ``p2-p4``.

    python -m evader_py.host.postrun --analysis-root DIR [--bag PATH --truth PATH]
        [--params PATH] [--replay-out DIR] [--stages p1|p2-p4|p1-p4]
        [--draws N] [--seed INT] [--jobs N] [--world ideal|realistic]
"""

from __future__ import annotations

import argparse
import logging
from collections.abc import Sequence
from pathlib import Path
from typing import Any

from evader_py.host.analyze.bag_analyze_cli import execute as analyze_bag
from evader_py.host.grade import grade_mc
from evader_py.host.pool import pool_replays
from evader_py.host.replay_io import list_valid_replays
from evader_py.host.simulate import WORLDS, run_simulate

log = logging.getLogger(__name__)

_STAGE_ALIASES = {
    "p1": ("p1",),
    "p2": ("p2",),
    "p3": ("p3",),
    "p4": ("p4",),
    "p2-p4": ("p2", "p3", "p4"),
    "p1-p4": ("p1", "p2", "p3", "p4"),
}


def parse_stages(raw: str | Sequence[str]) -> tuple[str, ...]:
    """Expand a stages flag into an ordered unique tuple of ``p1``..``p4``."""
    tokens: list[str]
    if isinstance(raw, str):
        tokens = [part.strip() for part in raw.replace(",", " ").split() if part.strip()]
    else:
        tokens = [str(part).strip() for part in raw if str(part).strip()]
    if not tokens:
        return ("p1",)
    stages: list[str] = []
    for token in tokens:
        key = token.lower()
        if key not in _STAGE_ALIASES:
            raise ValueError(
                f"unknown stages value {token!r}; expected p1, p2, p3, p4, p2-p4, or p1-p4"
            )
        for stage in _STAGE_ALIASES[key]:
            if stage not in stages:
                stages.append(stage)
    return tuple(stages)


def run_postrun(  # noqa: PLR0913
    analysis_root: Path,
    *,
    bag: Path | None = None,
    truth: Path | None = None,
    params: Path | None = None,
    replay_out: Path | None = None,
    stages: Sequence[str] = ("p1",),
    mc_draws: int = 20,
    mc_seed: int = 0,
    mc_jobs: int | None = None,
    mc_world: str = "ideal",
) -> dict[str, Any]:
    """Run requested post-run stages under ``analysis_root``.

    P1 analyzes ``bag`` into ``replay_out`` (or ``analysis_root/runs/<stamp>``).
    P2–P4 operate on every valid folder under ``analysis_root/runs``.
    """
    wanted = parse_stages(stages)
    analysis_root = analysis_root.resolve()
    runs_root = analysis_root / "runs"
    result: dict[str, Any] = {"stages": list(wanted), "analysis_root": str(analysis_root)}

    if "p1" in wanted:
        if bag is None:
            raise ValueError("P1 requires --bag")
        if truth is None:
            raise ValueError("P1 requires --truth")
        status = analyze_bag(
            bag,
            params_path=params,
            truth_path=truth,
            out=replay_out,
        )
        result["p1"] = {
            "bag": str(bag),
            "truth": str(truth),
            "out": str(replay_out) if replay_out is not None else None,
            "status": status,
        }
        if status != 0:
            log.error("postrun: P1 failed (status=%s); skipping later stages", status)
            result["skipped"] = [s for s in wanted if s != "p1"]
            return result

    need_cohort = any(stage in wanted for stage in ("p2", "p3", "p4"))
    if not need_cohort:
        return result

    replay_dirs = list_valid_replays(runs_root)
    result["replay_dirs"] = [str(path) for path in replay_dirs]
    if not replay_dirs:
        log.warning("postrun: no valid replay folders under %s", runs_root)
        return result

    cohorts_dir = analysis_root / "cohorts"

    if "p2" in wanted:
        log.info("postrun: P2 pool (%d replays) -> %s", len(replay_dirs), cohorts_dir)
        pool_replays(replay_dirs, cohorts_dir)
        result["p2"] = {"out": str(cohorts_dir)}

    if "p3" in wanted:
        if "p2" not in wanted and not any(cohorts_dir.glob("*/distributions.json")):
            # Ensure pool exists when caller requests P3 alone against existing runs.
            log.info("postrun: P2 pool required before P3; running pool first")
            pool_replays(replay_dirs, cohorts_dir)
            result["p2"] = {"out": str(cohorts_dir)}
        log.info(
            "postrun: P3 simulate (draws=%s seed=%s) -> %s/*/mc",
            mc_draws,
            mc_seed,
            cohorts_dir,
        )
        run_simulate(
            replay_dirs,
            cohorts_dir,
            mc_draws,
            seed=mc_seed,
            jobs=mc_jobs,
            world=mc_world,
        )
        result["p3"] = {
            "out": str(cohorts_dir),
            "draws": mc_draws,
            "seed": mc_seed,
            "world": mc_world,
        }

    if "p4" in wanted:
        if "p3" not in wanted and not any(cohorts_dir.glob("*/mc/draw_*")):
            raise ValueError(f"P4 requires MC output under {cohorts_dir}/*/mc; run P3 first")
        log.info("postrun: P4 grade -> %s/*/grade", cohorts_dir)
        grade_mc(replay_dirs, cohorts_dir)
        result["p4"] = {"out": str(cohorts_dir)}

    return result


def main(argv: list[str] | None = None) -> int:
    """CLI entry for post-run orchestration."""
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    parser = argparse.ArgumentParser(
        prog="python -m evader_py.host.postrun",
        description="Run P1 and/or P2–P4 under an analysis root (default stages: p1)",
    )
    parser.add_argument(
        "--analysis-root",
        type=Path,
        required=True,
        help="Analysis root containing runs/ and cohorts/",
    )
    parser.add_argument("--bag", type=Path, default=None, help="Closed bag for P1")
    parser.add_argument("--truth", type=Path, default=None, help="Truth jsonl for P1")
    parser.add_argument("--params", type=Path, default=None, help="Optional params yaml overlay")
    parser.add_argument(
        "--replay-out",
        type=Path,
        default=None,
        help="P1 output folder (default: <analysis-root>/runs/<stamp>)",
    )
    parser.add_argument(
        "--stages",
        default="p1",
        help="p1 (default), p2-p4, p1-p4, or a comma/space list of p1..p4",
    )
    parser.add_argument("--draws", type=int, default=20, help="MC draws for P3 (default: 20)")
    parser.add_argument("--seed", type=int, default=0, help="MC seed for P3 (default: 0)")
    parser.add_argument("--jobs", type=int, default=None, help="P3 worker count")
    parser.add_argument(
        "--world",
        choices=WORLDS,
        default="ideal",
        help="P3 replay world: ideal (truth restart, known LED ids) or realistic",
    )
    args = parser.parse_args(argv)

    try:
        stages = parse_stages(args.stages)
    except ValueError as exc:
        parser.error(str(exc))

    if "p1" in stages and (args.bag is None or args.truth is None):
        parser.error("P1 requires --bag and --truth")

    run_postrun(
        args.analysis_root,
        bag=args.bag,
        truth=args.truth,
        params=args.params,
        replay_out=args.replay_out,
        stages=stages,
        mc_draws=args.draws,
        mc_seed=args.seed,
        mc_jobs=args.jobs,
        mc_world=args.world,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
