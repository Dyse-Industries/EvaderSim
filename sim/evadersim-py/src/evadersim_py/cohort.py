#!/usr/bin/env python3
"""Generate a seeded closed-path sim cohort; P1 per case, then one P2-P4 pass."""

from __future__ import annotations

import argparse
import logging
import os
import sys
from itertools import product
from pathlib import Path

from evadersim_py.runtime import run_analysis_oneshot, run_test

log = logging.getLogger(__name__)

ROOT = Path(__file__).resolve().parents[4]
SIM_DIR = ROOT / "sim"
STATUS_PATH = SIM_DIR / "results" / "cohort.status"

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


def _reset_status(n: int, rover_model: str) -> None:
    """Start a fresh append-only progress log for ``tail -f``."""
    STATUS_PATH.parent.mkdir(parents=True, exist_ok=True)
    STATUS_PATH.write_text(f"0/{n} start rover_model={rover_model}\n", encoding="utf-8")


def _append_status(line: str) -> None:
    """Append one progress line (flush so ``tail -f`` sees it)."""
    STATUS_PATH.parent.mkdir(parents=True, exist_ok=True)
    with STATUS_PATH.open("a", encoding="utf-8") as fh:
        fh.write(line + "\n")
        fh.flush()


def main(argv: list[str] | None = None) -> int:
    """Run the closed-path cohort sweep; returns process status."""
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    parser = argparse.ArgumentParser(
        description="Run closed-path cohort sweep (P1 per case, then P2-P4)."
    )
    parser.add_argument("--shapes", nargs="+", default=list(SHAPES), choices=SHAPES)
    parser.add_argument("--sizes", nargs="+", default=list(SIZES), choices=list(SIZES))
    parser.add_argument("--speeds", nargs="+", default=list(SPEEDS), choices=list(SPEEDS))
    parser.add_argument(
        "--seeds", type=int, default=1, help="Number of seeds per (shape, size, speed)"
    )
    parser.add_argument(
        "--rover-model",
        default="evadersim_rover",
        help="Gazebo rover model name (evadersim_rover or evadersim_rover_heavy)",
    )
    parser.add_argument("--dry-run", action="store_true", help="Print commands without executing")
    parser.add_argument(
        "--no-postrun",
        action="store_true",
        help="Skip the P2-P4 pass after the cases (P1 still runs per case)",
    )
    args = parser.parse_args(argv)

    cases = list(product(args.shapes, args.sizes, args.speeds, range(args.seeds)))
    n = len(cases)
    _reset_status(n, args.rover_model)
    log.info("cohort: %d cases rover_model=%s (progress: %s)", n, args.rover_model, STATUS_PATH)

    failed: list[tuple[str, int]] = []
    for i, (shape, size, speed, seed) in enumerate(cases, start=1):
        rover_suffix = "" if args.rover_model == "evadersim_rover" else f"_{args.rover_model}"
        case_name = f"cohort_{shape}_{size}_{speed}_s{seed}{rover_suffix}"
        label = f"{shape}/{size}/{speed} s{seed} {args.rover_model}"
        left = n - i
        # A fresh STAMP per case gives each case its own P1 folder (runs/<stamp>).
        os.environ.pop("STAMP", None)
        os.environ.update(
            {
                "TEST": "track",
                "CASE": case_name,
                "COHORT_SHAPE": shape,
                "COHORT_SIZE_M": str(SIZES[size]),
                "COHORT_SPEED_MPS": str(SPEEDS[speed]),
                "COHORT_SEED": str(seed),
                "ROVER_MODEL": args.rover_model,
                "PYTHONPATH": (
                    f"{SIM_DIR / 'evadersim-py' / 'src'}:"
                    f"{ROOT / 'ros' / 'src' / 'evader_operator'}:"
                    f"{os.environ.get('PYTHONPATH', '')}"
                ).rstrip(":"),
            }
        )
        _append_status(f"{i}/{n} running {label} ({left} left)")
        log.info("cohort [%d/%d] %s  (%d left)", i, n, label, left)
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

    # Failed cases are results: they stay in the cohort and P2-P4 still runs.
    case_status = 1 if failed else 0
    summary = f"{len(failed)} failed" if failed else "all passed"
    if failed:
        log.error("cohort: %d/%d cases failed", len(failed), n)
        for name, code in failed:
            log.error("  %s -> %s", name, code)

    if args.dry_run:
        _append_status(f"{n}/{n} done")
        log.info("cohort: dry-run complete (%d cases)", n)
        return 0

    if args.no_postrun:
        _append_status(f"{n}/{n} done ({summary}; p2-p4 skipped)")
        return case_status

    _append_status(f"{n}/{n} running p2-p4 ({summary})")
    log.info("cohort: %d/%d cases ran (%s); running P2-P4", n, n, summary)
    analysis_root = SIM_DIR / "results" / "analysis"
    try:
        sys.path.insert(0, str(ROOT / "evader-py" / "src"))
        from evader_py.host.postrun import run_postrun

        run_postrun(analysis_root, stages="p2-p4")
        _append_status(f"{n}/{n} done ({summary})")
        return case_status
    except Exception as exc:
        log.warning("cohort: host postrun failed (%s); falling back to analysis image", exc)
        status = run_analysis_oneshot(SIM_DIR, stages="p2-p4")
        if status == 0:
            _append_status(f"{n}/{n} done ({summary})")
            return case_status
        _append_status(f"{n}/{n} failed p2-p4 status_code={status}")
        return status


if __name__ == "__main__":
    raise SystemExit(main())
