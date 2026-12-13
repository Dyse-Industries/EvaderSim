"""evader: the modelling pipeline, run on bags and result folders. No sim needed.

    evader analyze --root DIR --run RUN_DIR [--stamp STAMP] [--params PATH]
    evader analyze (--root DIR | --out DIR) --bag BAG [--truth PATH] [--params PATH]
    evader score --root DIR [--draws N] [--seed N] [--world ideal|realistic] [--jobs N]
    evader pool --root DIR
    evader sample --root DIR [--draws N] [--seed N] [--world ideal|realistic] [--jobs N]
    evader grade --root DIR
    evader design CONFIG --out DIR [--jobs N]
    evader scenario [runner flags]
    evader scenario-page FOLDER [--out PATH]
    evader prune bags --results DIR [--open] [--yes]
    evader prune stale --root DIR [--yes]

``--root`` is the analysis root: ``runs/<stamp>/`` per analyzed bag, ``groups/<id>/``
per group of runs that share model, environment and software hashes.
``score`` is pool, then sample, then grade, over every valid folder in ``runs/``.
"""

from __future__ import annotations

import argparse
import logging
import sys
from collections.abc import Sequence
from pathlib import Path

from evader_py.host.sample import WORLDS

log = logging.getLogger("evader")


def _add_sample_flags(p: argparse.ArgumentParser) -> None:
    p.add_argument("--draws", type=int, default=20, help="Latin hypercube draws (default 20)")
    p.add_argument("--seed", type=int, default=0, help="base seed (default 0)")
    p.add_argument(
        "--world",
        choices=WORLDS,
        default="ideal",
        help="ideal: truth restarts, recorded LED ids, exact camera pose; realistic: none of those",
    )
    p.add_argument("--jobs", type=int, default=None, help="parallel draws (default: CPU count)")


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="evader", description=__doc__.split("\n\n")[0])
    sub = parser.add_subparsers(dest="cmd", required=True, metavar="COMMAND")

    p = sub.add_parser("analyze", help="replay one bag into runs/<stamp>/")
    p.add_argument("--root", type=Path, help="analysis root (writes runs/<stamp>/)")
    src = p.add_mutually_exclusive_group(required=True)
    src.add_argument("--run", type=Path, help="sim run folder (closed bag and truth_<stamp>.jsonl)")
    src.add_argument("--bag", type=Path, help="one bag file")
    p.add_argument("--stamp", help="with --run: the session stamp (default: newest closed bag)")
    p.add_argument("--truth", type=Path, help="with --bag: truth jsonl")
    p.add_argument("--params", type=Path, help="yaml overlay; replaces only the keys it contains")
    p.add_argument("--out", type=Path, help="output folder instead of <root>/runs/<stamp>/")
    p.add_argument(
        "--ir",
        action="store_true",
        help="also compare each bore IR frame with its reproduction (ir_compare.jsonl) "
        "and write the reproduction at every camera_info stamp (ir_reproduction.mcap)",
    )

    p = sub.add_parser("score", help="pool, sample and grade every analyzed run")
    p.add_argument("--root", type=Path, required=True, help="analysis root")
    _add_sample_flags(p)

    p = sub.add_parser("pool", help="pool analyzed runs into groups/<id>/")
    p.add_argument("--root", type=Path, required=True, help="analysis root")
    p = sub.add_parser("sample", help="replay draws from each group's pooled parameters")
    p.add_argument("--root", type=Path, required=True, help="analysis root")
    _add_sample_flags(p)
    p = sub.add_parser("grade", help="grade each group's draws against truth")
    p.add_argument("--root", type=Path, required=True, help="analysis root")

    p = sub.add_parser("design", help="pre-run declare, fit, synthesize")
    p.add_argument("config", type=Path, help="design configuration JSON")
    p.add_argument("--out", type=Path, required=True, help="output folder for models/ and manifest")
    p.add_argument("--jobs", type=int, default=None, help="thread pool workers")

    sub.add_parser("scenario", help="host scenario runner (flags: evader scenario --help)")
    p = sub.add_parser("scenario-page", help="write replay.html for a scenario-runner folder")
    p.add_argument("folder")
    p.add_argument("--out")

    p = sub.add_parser("prune", help="list or delete corrupt bags or stale runs (dry run)")
    what = p.add_subparsers(dest="what", required=True, metavar="WHAT")
    q = what.add_parser("bags", help="bags that fail the analyze topic gate")
    q.add_argument("--results", type=Path, required=True, help="results tree to search")
    q.add_argument("--open", action="store_true", help="also open bags with no metadata.yaml")
    q.add_argument("--yes", action="store_true", help="delete (default is a dry run)")
    q = what.add_parser("stale", help="runs whose manifest predates the current schema")
    q.add_argument("--root", type=Path, required=True, help="analysis root")
    q.add_argument("--yes", action="store_true", help="delete (default is a dry run)")
    return parser


def _analyze(args: argparse.Namespace, parser: argparse.ArgumentParser) -> int:
    from evader_py.host.analyze.bag_analyze_cli import execute
    from evader_py.host.analyze.companion_bag_reader import session_stamp
    from evader_py.host.analyze.run_folder import find_run_inputs

    if args.root is None and args.out is None:
        parser.error("analyze needs --root or --out")
    if args.run is not None:
        if args.truth is not None:
            parser.error("--truth goes with --bag; --run finds truth_<stamp>.jsonl")
        inputs, reason = find_run_inputs(args.run, args.stamp)
        if inputs is None:
            log.info("analyze: nothing to analyze: %s", reason)
            return 0
        if inputs.truth is None:
            log.info("analyze: nothing to analyze: no truth file for %s", inputs.bag)
            return 0
        bag, truth, stamp = inputs.bag, inputs.truth, inputs.stamp
    else:
        if args.stamp is not None:
            parser.error("--stamp goes with --run")
        bag, truth, stamp = args.bag, args.truth, session_stamp(args.bag.name)
    out = args.out if args.out is not None else args.root / "runs" / stamp
    log.info("analyze: bag=%s truth=%s out=%s", bag, truth, out)
    return execute(bag, args.params, truth, out=out, ir=args.ir)


def _runs(root: Path) -> list[Path]:
    from evader_py.host.replay_io import list_valid_replays

    runs = list_valid_replays(root.resolve() / "runs")
    if not runs:
        raise ValueError(f"no analyzed runs under {root / 'runs'}")
    return runs


def _stages(args: argparse.Namespace) -> int:
    from evader_py.host.grade import grade_mc
    from evader_py.host.pool import pool_replays
    from evader_py.host.sample import run_sample

    runs = _runs(args.root)
    groups = args.root.resolve() / "groups"
    steps = ("pool", "sample", "grade") if args.cmd == "score" else (args.cmd,)
    for step in steps:
        log.info("%s: %d runs -> %s", step, len(runs), groups)
        if step == "pool":
            pool_replays(runs, groups)
        elif step == "sample":
            run_sample(runs, groups, args.draws, seed=args.seed, jobs=args.jobs, world=args.world)
        else:
            grade_mc(runs, groups)
    return 0


def _prune(args: argparse.Namespace) -> int:
    from evader_py.host import prune

    if args.what == "bags":
        targets = prune.collect_corrupt(args.results.resolve(), include_open=args.open)
        return prune.report_and_delete(targets, yes=args.yes, what="corrupt bags")
    targets = prune.collect_stale(args.root.resolve() / "runs")
    return prune.report_and_delete(targets, yes=args.yes, what="stale runs")


def main(argv: Sequence[str] | None = None) -> int:
    """Run the ``evader`` command line; returns the process status.

    Leaves logging alone, so callers that import it keep their own configuration.
    """
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv[:1] == ["scenario"]:
        from evader_py.host.scenario.filter_scenario_runner import main as scenario_main

        scenario_main(argv[1:])
        return 0
    parser = _parser()
    args = parser.parse_args(argv)
    try:
        if args.cmd == "analyze":
            return _analyze(args, parser)
        if args.cmd in ("score", "pool", "sample", "grade"):
            return _stages(args)
        if args.cmd == "design":
            from evader_py.host.design import run_design

            run_design(args.config, args.out, jobs=args.jobs)
            return 0
        if args.cmd == "scenario-page":
            from evader_py.host.scenario.scenario_replay_page import write_replay

            log.info("wrote %s", write_replay(args.folder, args.out))
            return 0
        return _prune(args)
    except ValueError as exc:
        log.error("%s: %s", args.cmd, exc)
        return 1


def run() -> None:
    """Console entry point: log to stdout, then exit with ``main``'s status."""
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    raise SystemExit(main())
