#!/usr/bin/env python3
"""Run a grid of closed-path track cases; analyze each, then ``evader score`` once.

Cases iterate vehicles first, then worlds, then paths (shape, size, speed, seed), so a
sweep cut short still covers every vehicle and world it reached.
"""

from __future__ import annotations

import argparse
import logging
import os
from itertools import product
from pathlib import Path

from evadersim_py.runtime import ANALYSIS_ROOT, run_evader, run_test

log = logging.getLogger(__name__)

ROOT = Path(__file__).resolve().parents[4]
SIM_DIR = ROOT / "sim"
STATUS_PATH = SIM_DIR / "results" / "sweep.status"

ROVER_MODELS = ("evadersim_rover", "evadersim_rover_heavy")
# World files under sim/assets/worlds; the world name is the file stem.
WORLDS = ("air_ground", "offroad_drive")
SHAPES = ("rectangle", "triangle", "asterisk")
SIZES = {
    "small": 4.0,
    "medium": 8.0,
    "large": 12.0,
}
SPEEDS = {
    "slow": 0.8,
    "nominal": 1.5,
    "fast": 2.4,
}


def _reset_status(n: int, rover_models: list[str], worlds: list[str]) -> None:
    """Start a fresh append-only progress log for ``tail -f``."""
    STATUS_PATH.parent.mkdir(parents=True, exist_ok=True)
    STATUS_PATH.write_text(
        f"0/{n} start rover_models={','.join(rover_models)} worlds={','.join(worlds)}\n",
        encoding="utf-8",
    )


def _short(rover_model: str) -> str:
    """Case-name tag for a rover model (``evadersim_rover_heavy`` -> ``rover_heavy``)."""
    return rover_model.removeprefix("evadersim_")


def _append_status(line: str) -> None:
    """Append one progress line (flush so ``tail -f`` sees it)."""
    STATUS_PATH.parent.mkdir(parents=True, exist_ok=True)
    with STATUS_PATH.open("a", encoding="utf-8") as fh:
        fh.write(line + "\n")
        fh.flush()


def main(argv: list[str] | None = None) -> int:
    """Run the closed-path sweep; returns process status."""
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    parser = argparse.ArgumentParser(
        prog="evadersim sweep",
        description="Run the closed-path track grid; analyze each case, then evader score once.",
    )
    parser.add_argument("--shapes", nargs="+", default=list(SHAPES), choices=SHAPES)
    parser.add_argument("--sizes", nargs="+", default=list(SIZES), choices=list(SIZES))
    parser.add_argument("--speeds", nargs="+", default=list(SPEEDS), choices=list(SPEEDS))
    parser.add_argument(
        "--seeds", type=int, default=1, help="Number of seeds per (shape, size, speed)"
    )
    parser.add_argument(
        "--rover-models",
        nargs="+",
        default=[ROVER_MODELS[0]],
        choices=ROVER_MODELS,
        help="Gazebo rover models, outermost loop (default evadersim_rover)",
    )
    parser.add_argument(
        "--worlds",
        nargs="+",
        default=[WORLDS[0]],
        choices=WORLDS,
        help="worlds under assets/worlds, second loop (default air_ground)",
    )
    parser.add_argument(
        "--overnight",
        action="store_true",
        help="every rover model and every world (other flags still narrow the paths)",
    )
    parser.add_argument("--dry-run", action="store_true", help="Print commands without executing")
    parser.add_argument(
        "--no-score",
        action="store_true",
        help="Skip evader score after the cases (each case is still analyzed)",
    )
    args = parser.parse_args(argv)

    rover_models = list(ROVER_MODELS) if args.overnight else args.rover_models
    worlds = list(WORLDS) if args.overnight else args.worlds
    cases = list(
        product(rover_models, worlds, args.shapes, args.sizes, args.speeds, range(args.seeds))
    )
    n = len(cases)
    _reset_status(n, rover_models, worlds)
    log.info(
        "sweep: %d cases rover_models=%s worlds=%s (progress: %s)",
        n,
        ",".join(rover_models),
        ",".join(worlds),
        STATUS_PATH,
    )

    failed: list[tuple[str, int]] = []
    for i, (rover_model, world, shape, size, speed, seed) in enumerate(cases, start=1):
        case_name = f"sweep_{_short(rover_model)}_{world}_{shape}_{size}_{speed}_s{seed}"
        label = f"{_short(rover_model)}/{world}/{shape}/{size}/{speed} s{seed}"
        left = n - i
        # A fresh STAMP per case gives each case its own analysis folder (runs/<stamp>).
        os.environ.pop("STAMP", None)
        os.environ.update(
            {
                "TEST": "track",
                "CASE": case_name,
                "SWEEP_SHAPE": shape,
                "SWEEP_SIZE_M": str(SIZES[size]),
                "SWEEP_SPEED_MPS": str(SPEEDS[speed]),
                "SWEEP_SEED": str(seed),
                "ROVER_MODEL": rover_model,
                "WORLD_FILE": f"/sim/assets/worlds/{world}.sdf",
                "WORLD_NAME": world,
                "PYTHONPATH": (
                    f"{SIM_DIR / 'evadersim-py' / 'src'}:"
                    f"{ROOT / 'ros' / 'src' / 'evader_operator'}:"
                    f"{os.environ.get('PYTHONPATH', '')}"
                ).rstrip(":"),
            }
        )
        _append_status(f"{i}/{n} running {label} ({left} left)")
        log.info("sweep [%d/%d] %s  (%d left)", i, n, label, left)
        if args.dry_run:
            _append_status(f"{i}/{n} dry-run {label}")
            continue
        status = run_test(SIM_DIR, "track")
        if status != 0:
            log.error("case failed: %s (exit %s)", case_name, status)
            failed.append((case_name, status))
            _append_status(f"{i}/{n} failed {label} status_code={status}")
        else:
            _append_status(f"{i}/{n} ok {label}")

    # Failed cases are results: they stay in the analysis root and scoring still runs.
    case_status = 1 if failed else 0
    summary = f"{len(failed)} failed" if failed else "all passed"
    if failed:
        log.error("sweep: %d/%d cases failed", len(failed), n)
        for name, code in failed:
            log.error("  %s -> %s", name, code)

    if args.dry_run:
        _append_status(f"{n}/{n} done")
        log.info("sweep: dry-run complete (%d cases)", n)
        return 0

    if args.no_score:
        _append_status(f"{n}/{n} done ({summary}; score skipped)")
        return case_status

    _append_status(f"{n}/{n} running evader score ({summary})")
    log.info("sweep: %d/%d cases ran (%s); running evader score", n, n, summary)
    status = run_evader(SIM_DIR, "score", "--root", ANALYSIS_ROOT)
    if status != 0:
        _append_status(f"{n}/{n} failed score status_code={status}")
        return status
    _append_status(f"{n}/{n} done ({summary})")
    return case_status


if __name__ == "__main__":
    raise SystemExit(main())
