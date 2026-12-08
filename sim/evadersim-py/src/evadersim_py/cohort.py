#!/usr/bin/env python3
"""Generate a seeded closed-path sim cohort and run P1-P4 verification."""

from __future__ import annotations

import argparse
import logging
import os
import subprocess
from itertools import product
from pathlib import Path

log = logging.getLogger(__name__)

ROOT = Path(__file__).resolve().parents[4]
RUN_SET = ROOT / "sim" / "scripts" / "run_set.sh"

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


def main(argv: list[str] | None = None) -> int:
    """Run the closed-path cohort sweep; returns process status."""
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    parser = argparse.ArgumentParser(description="Run closed-path cohort sweep and P1-P4 analysis.")
    parser.add_argument("--shapes", nargs="+", default=list(SHAPES), choices=SHAPES)
    parser.add_argument("--sizes", nargs="+", default=list(SIZES), choices=list(SIZES))
    parser.add_argument("--speeds", nargs="+", default=list(SPEEDS), choices=list(SPEEDS))
    parser.add_argument(
        "--seeds", type=int, default=1, help="Number of seeds per (shape, size, speed)"
    )
    parser.add_argument("--dry-run", action="store_true", help="Print commands without executing")
    args = parser.parse_args(argv)

    cases = list(product(args.shapes, args.sizes, args.speeds, range(args.seeds)))
    log.info("cohort: %d cases", len(cases))

    failed: list[tuple[str, int]] = []
    for shape, size, speed, seed in cases:
        case_name = f"cohort_{shape}_{size}_{speed}_s{seed}"
        env = os.environ.copy()
        env.update(
            {
                "TEST": "track",
                "CASE": case_name,
                "COHORT_SHAPE": shape,
                "COHORT_SIZE_M": str(SIZES[size]),
                "COHORT_SPEED_MPS": str(SPEEDS[speed]),
                "COHORT_SEED": str(seed),
                "PYTHONPATH": f"{ROOT / 'sim' / 'evadersim-py' / 'src'}:{ROOT / 'ros' / 'src' / 'evader_operator'}:{env.get('PYTHONPATH', '')}".rstrip(
                    ":"
                ),
            }
        )
        log.info(
            "-> %s (size=%sm, speed=%sm/s, seed=%s)",
            case_name,
            SIZES[size],
            SPEEDS[speed],
            seed,
        )
        if args.dry_run:
            continue
        result = subprocess.run(["bash", str(RUN_SET), "track"], env=env, cwd=ROOT, check=False)
        if result.returncode != 0:
            log.error("case failed: %s (exit %s)", case_name, result.returncode)
            failed.append((case_name, result.returncode))

    if failed:
        log.error("cohort: %d/%d cases failed", len(failed), len(cases))
        for name, code in failed:
            log.error("  %s -> %s", name, code)
        return 1
    log.info("cohort: %d/%d cases passed", len(cases), len(cases))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
