"""CLI entry point for evader_py.replay: reindex."""

import argparse
import sys
from pathlib import Path

from evader_py.replay.store import ReplayStore


def main(argv: list[str] | None = None) -> int:
    """Rebuild tag symlinks from ``runs/*.h5``."""
    parser = argparse.ArgumentParser(prog="python -m evader_py.replay")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_idx = sub.add_parser("reindex", help="Rebuild relative tag symlinks from runs/*.h5.")
    p_idx.add_argument("--root", type=Path, default=Path("replay"), help="Replay root directory.")

    args = parser.parse_args(argv)
    links = ReplayStore(args.root).reindex()
    sys.stdout.write(f"reindexed {len(links)} symlink(s)\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
