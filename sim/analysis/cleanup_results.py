#!/usr/bin/env python
"""Remove analysis artifacts and/or companion bags under sim/results.

Complement to ``run.sh`` / ``param_stats.py``. Host-side only.
Default is dry-run; pass ``--yes`` to delete.

Examples:
  sim/analysis/cleanup_results.py --bag path/to/bag.mcap --analysis --bags
  sim/analysis/cleanup_results.py --stem 2026-12-04_19-27-34_sim_session_0 --analysis
  sim/analysis/cleanup_results.py --stamp 2026-12-04_19-27-34 --bags --analysis --yes
  sim/analysis/cleanup_results.py --pool --yes
  sim/analysis/cleanup_results.py --all-analysis --yes
"""

from __future__ import annotations

import argparse
import logging
import shutil
from dataclasses import dataclass
from pathlib import Path

log = logging.getLogger(__name__)


@dataclass(frozen=True)
class Roots:
    """Results tree roots."""

    root: Path
    results: Path
    analysis: Path
    pool: Path


def main(argv: list[str] | None = None) -> int:
    """List or delete selected results. Returns process status."""
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    args = _parse(argv)
    roots = _roots(args.results)

    if not any((args.analysis, args.bags, args.pool, args.all_analysis, args.all_bags)):
        log.error(
            "cleanup_results: choose at least one of --analysis --bags --pool "
            "--all-analysis --all-bags"
        )
        return 2

    targets = _collect_targets(args, roots)
    return _report_and_delete(targets, yes=args.yes)


def _collect_targets(args: argparse.Namespace, roots: Roots) -> list[Path]:
    """Build the unique existing paths selected by the CLI flags."""
    targets: list[Path] = []
    if args.all_analysis:
        targets.extend(_analysis_children(roots))
    if args.all_bags:
        targets.extend(_all_companion_bags(roots))
    if args.pool and roots.pool.exists():
        targets.append(roots.pool)

    stems = _resolve_stems(args)
    stamps = _resolve_stamps(args, stems)
    if args.analysis and not args.all_analysis:
        for stem in stems:
            path = roots.analysis / stem
            if path.exists():
                targets.append(path)
            else:
                log.error("cleanup_results: missing analysis folder %s", path)
    if args.bags and not args.all_bags:
        for stamp in stamps:
            targets.extend(_bags_for_stamp(roots, stamp))
            targets.extend(_truth_for_stamp(roots, stamp))
    return _unique_existing(roots, targets)


def _report_and_delete(targets: list[Path], *, yes: bool) -> int:
    """Print the dry-run or delete the collected paths."""
    if not targets:
        log.info("cleanup_results: nothing to remove")
        return 0

    mode = "DELETE" if yes else "dry-run"
    log.info("cleanup_results: %s (%d path(s))", mode, len(targets))
    for path in targets:
        kind = "dir" if path.is_dir() else "file"
        log.info("  %s  %s", kind, path)

    if not yes:
        log.info("cleanup_results: re-run with --yes to delete")
        return 0

    for path in targets:
        if path.is_dir():
            shutil.rmtree(path)
        else:
            path.unlink()
    log.info("cleanup_results: removed %d path(s)", len(targets))
    return 0


def _parse(argv: list[str] | None) -> argparse.Namespace:
    """Parse cleanup CLI arguments."""
    default_results = Path(__file__).resolve().parents[2] / "sim" / "results"
    parser = argparse.ArgumentParser(
        description="Clean analysis folders and/or companion bags under sim/results."
    )
    parser.add_argument("--bag", type=Path, help="MCAP path; derives stem/stamp")
    parser.add_argument(
        "--stem", action="append", default=[], help="analysis folder name (repeatable)"
    )
    parser.add_argument("--stamp", action="append", default=[], help="session stamp (repeatable)")
    parser.add_argument(
        "--analysis", action="store_true", help="remove sim/results/analysis/<stem>"
    )
    parser.add_argument(
        "--bags",
        action="store_true",
        help="remove companion bag dirs and stamp-specific truth_*.jsonl",
    )
    parser.add_argument("--pool", action="store_true", help="remove analysis/param_stats pool")
    parser.add_argument(
        "--all-analysis", action="store_true", help="remove every child of analysis/"
    )
    parser.add_argument(
        "--all-bags",
        action="store_true",
        help="remove every companion/* directory under results",
    )
    parser.add_argument("--yes", action="store_true", help="actually delete (default is dry-run)")
    parser.add_argument("--results", type=Path, default=default_results, help="results root")
    return parser.parse_args(argv)


def _roots(results: Path) -> Roots:
    """Resolve results, analysis, and pool roots from ``--results``."""
    results = results.resolve()
    return Roots(
        root=results.parent.parent if results.name == "results" else results,
        results=results,
        analysis=results / "analysis",
        pool=results / "analysis" / "param_stats",
    )


def _resolve_stems(args: argparse.Namespace) -> list[str]:
    """Collect analysis folder stems from ``--stem`` and ``--bag``."""
    stems = list(args.stem)
    if args.bag is not None:
        bag = Path(args.bag)
        stems.append(bag.stem)
        # Companion layout: …/companion/<stamp>_sim_session/<stamp>_sim_session_0.mcap
        parent = bag.parent.name
        if parent.endswith("_sim_session") or "_sim_session" in parent:
            stems.append(f"{parent}_0" if not parent.endswith("_0") else parent)
    return _unique(stems)


def _resolve_stamps(args: argparse.Namespace, stems: list[str]) -> list[str]:
    """Collect session stamps from ``--stamp``, stems, and ``--bag``."""
    stamps = list(args.stamp)
    for stem in stems:
        stamps.append(_session_stamp(stem))
    if args.bag is not None:
        parent = Path(args.bag).parent.name
        stamps.append(_session_stamp(parent))
    return _unique(stamps)


def _session_stamp(stem: str) -> str:
    """Strip ``_0`` / ``_sim_session`` suffixes from an analysis stem."""
    name = stem[:-2] if stem.endswith("_0") else stem
    suffix = "_sim_session"
    if name.endswith(suffix):
        name = name[: -len(suffix)]
    return name


def _analysis_children(roots: Roots) -> list[Path]:
    """Return every child under the analysis root."""
    if not roots.analysis.is_dir():
        return []
    return sorted(roots.analysis.iterdir())


def _all_companion_bags(roots: Roots) -> list[Path]:
    """Return every companion session directory under results."""
    if not roots.results.is_dir():
        return []
    return sorted(roots.results.glob("**/companion/*"))


def _bags_for_stamp(roots: Roots, stamp: str) -> list[Path]:
    """Return companion directories whose names contain ``stamp``."""
    if not roots.results.is_dir():
        return []
    return sorted(p for p in roots.results.glob("**/companion/*") if stamp in p.name)


def _truth_for_stamp(roots: Roots, stamp: str) -> list[Path]:
    """Return stamp-specific truth JSONL files under results."""
    if not roots.results.is_dir():
        return []
    return sorted(
        p
        for p in roots.results.rglob("truth*.jsonl")
        if p.name == f"truth_{stamp}.jsonl" or (stamp in p.name and p.name != "truth.jsonl")
    )


def _unique(items: list[str]) -> list[str]:
    """Preserve order while dropping empty and duplicate strings."""
    seen: set[str] = set()
    out: list[str] = []
    for item in items:
        if not item or item in seen:
            continue
        seen.add(item)
        out.append(item)
    return out


def _unique_existing(roots: Roots, paths: list[Path]) -> list[Path]:
    """Drop missing paths and refuse to delete results/analysis roots."""
    forbidden = {roots.results.resolve(), roots.analysis.resolve()}
    seen: set[Path] = set()
    out: list[Path] = []
    for path in paths:
        key = path.resolve()
        if key in seen or not path.exists():
            continue
        if key in forbidden:
            log.error("cleanup_results: refusing to remove root %s", path)
            continue
        seen.add(key)
        out.append(path)
    return sorted(out, key=lambda p: str(p))


if __name__ == "__main__":
    raise SystemExit(main())
