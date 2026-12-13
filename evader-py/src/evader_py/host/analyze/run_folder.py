"""Find the bag and truth file of one sim run folder.

A closed bag is a child directory of the run that contains ``metadata.yaml``.
``<run>/truth_<stamp>.jsonl`` sits beside that bag. ``<run>/truth.jsonl`` is the
fallback truth file. A bag under ``<run>/companion/<stamp>/`` is still accepted.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from evader_py.host.analyze.companion_bag_reader import session_stamp


@dataclass(frozen=True)
class RunInputs:
    """One closed bag and its truth file."""

    bag: Path
    truth: Path | None
    stamp: str


def _closed_bag_dirs(companion: Path) -> list[Path]:
    if not companion.is_dir():
        return []
    return [d for d in companion.iterdir() if d.is_dir() and (d / "metadata.yaml").is_file()]


def _payload(bag_dir: Path) -> Path | None:
    for pattern in ("*.mcap", "*.mcap.zstd"):
        found = sorted(bag_dir.glob(pattern))
        if found:
            return found[0]
    return None


def find_run_inputs(run_dir: Path, stamp: str | None = None) -> tuple[RunInputs | None, str]:
    """The closed bag for ``stamp`` (else the newest closed bag) and its truth file.

    Returns ``(None, reason)`` when the run folder has nothing to analyze.
    """
    closed = _closed_bag_dirs(run_dir)
    closed.extend(_closed_bag_dirs(run_dir / "companion"))
    if stamp:
        closed = [d for d in closed if d.name == stamp]
    if not closed:
        which = f" for stamp {stamp}" if stamp else ""
        return None, f"no closed bag (metadata.yaml){which} under {run_dir}"
    bag_dir = max(closed, key=lambda d: (d / "metadata.yaml").stat().st_mtime)
    bag = _payload(bag_dir)
    if bag is None:
        return None, f"no .mcap in {bag_dir}"
    run_stamp = stamp or session_stamp(bag.name)
    truth = run_dir / f"truth_{run_stamp}.jsonl"
    if not truth.is_file():
        truth = run_dir / "truth.jsonl"
    return RunInputs(bag=bag, truth=truth if truth.is_file() else None, stamp=run_stamp), ""
