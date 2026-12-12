"""CLI entry point for evader_py.replay: extract and reindex."""

import argparse
import sys
from pathlib import Path

from evader_py.replay.extract import BagExtractor
from evader_py.replay.store import ReplayStore


def main(argv: list[str] | None = None) -> int:
    """CLI entrypoint for replay store operations."""
    parser = argparse.ArgumentParser(prog="python -m evader_py.replay")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_ext = sub.add_parser("extract", help="Extract ROS 2 bag(s) into canonical .h5 files.")
    p_ext.add_argument("bags", nargs="+", type=Path, help="Path(s) to ROS 2 bag directories.")
    p_ext.add_argument("--out", type=Path, default=Path("replay"), help="Replay root directory.")
    p_ext.add_argument(
        "--force", action="store_true", help="Overwrite existing canonical .h5 files."
    )

    p_idx = sub.add_parser(
        "reindex", help="Rebuild relative tag symlinks from canonical .h5 files."
    )
    p_idx.add_argument("--root", type=Path, default=Path("replay"), help="Replay root directory.")

    args = parser.parse_args(argv)
    if args.cmd == "extract":
        extractor = BagExtractor(args.out)
        for bag in args.bags:
            out = extractor.extract(bag, force=args.force)
            if out is None:
                sys.stdout.write(f"skip (exists): {bag}\n")
            else:
                sys.stdout.write(f"wrote: {out}\n")
        return 0
    if args.cmd == "reindex":
        links = ReplayStore(args.root).reindex()
        sys.stdout.write(f"reindexed {len(links)} symlink(s)\n")
        return 0
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
