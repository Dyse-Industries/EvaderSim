#!/usr/bin/env python
"""Remove companion bags that cannot pass the host analysis topic gate.

A bag directory under ``**/companion/<stamp>_*/`` is corrupt when it has no
``.mcap`` / ``.mcap.zstd`` payload, its metadata is unreadable, or its metadata
omits any ``CONSISTENCY_TOPICS`` entry (same gate as ``evader_py.host.analyze``).

Open bags (no ``metadata.yaml``) are left alone unless ``--open`` is set, so a
live recorder is not deleted by a standalone prune. ``evadersim stop|down``
does not invoke this script.

Default is dry-run; pass ``--yes`` to delete. Also removes stamp-matched
``truth_<stamp>.jsonl`` beside the companion tree.

``--stale`` instead removes replay folders under ``analysis/runs/`` whose
``manifest.json`` was written by older manifest code: its ``schema`` differs from
``MANIFEST_SCHEMA``, or it has no ``schema`` and lacks ``cohort_id`` or ``model``.
Bags are kept, so those runs can be analyzed again. Quarantined folders are
left alone (the pipeline already skips them).

Examples:
  sim/analysis/prune_bags.py
  sim/analysis/prune_bags.py --yes
  sim/analysis/prune_bags.py --open --yes
  sim/analysis/prune_bags.py --results path/to/results --yes
  sim/analysis/prune_bags.py --stale
"""

from __future__ import annotations

import argparse
import json
import logging
import shutil
from pathlib import Path

log = logging.getLogger(__name__)

try:
    from evader_py.host.analyze.companion_bag_reader import CONSISTENCY_TOPICS as _TOPICS
except ImportError:  # host may run without the package on PYTHONPATH
    _TOPICS = (
        "/uav/bore_ir/camera_info",
        "/tf_static",
        "/tf",
        "/ugv/mavros/rc/in",
        "/uav/beacon/observation",
        "/ugv/odom",
        "/uav/mavros/setpoint_velocity/cmd_vel",
    )

CONSISTENCY_TOPICS: tuple[str, ...] = tuple(_TOPICS)


def main(argv: list[str] | None = None) -> int:
    """List or delete corrupt companion bags. Returns process status."""
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    args = _parse(argv)
    results = args.results.resolve()
    if not results.is_dir():
        log.error("prune_bags: results root missing: %s", results)
        return 2

    if args.stale:
        try:
            from evader_py.host.manifest import MANIFEST_SCHEMA
        except ImportError as exc:
            log.error("prune_bags: --stale needs evader_py on PYTHONPATH: %s", exc)
            return 2
        targets = _collect_stale(results / "analysis" / "runs", MANIFEST_SCHEMA)
        return _report_and_delete(targets, yes=args.yes, what="stale replay folders")
    targets = _collect_corrupt(results, include_open=args.open)
    return _report_and_delete(targets, yes=args.yes)


def _collect_stale(runs: Path, schema: int) -> list[tuple[Path, str]]:
    """Return ``(path, reason)`` for each replay folder with an out-of-date manifest."""
    if not runs.is_dir():
        return []
    found: list[tuple[Path, str]] = []
    for run_dir in sorted(runs.iterdir()):
        manifest = run_dir / "manifest.json"
        if not manifest.is_file() or (run_dir / "quarantine.json").is_file():
            continue
        reason = _stale_reason(manifest, schema)
        if reason is not None:
            found.append((run_dir, reason))
    return found


def _stale_reason(manifest: Path, schema: int) -> str | None:
    """Return a short reason when ``manifest`` predates the current manifest code."""
    try:
        data = json.loads(manifest.read_text())
    except (OSError, json.JSONDecodeError) as exc:
        return f"manifest unreadable: {exc}"
    if not isinstance(data, dict):
        return "manifest is not an object"
    if "schema" in data:
        if data["schema"] != schema:
            return f"manifest schema {data['schema']} (current {schema})"
        return None
    missing = [key for key in ("cohort_id", "model") if key not in data]
    if missing:
        return "manifest without schema, missing " + ", ".join(missing)
    return None


def _collect_corrupt(results: Path, *, include_open: bool) -> list[tuple[Path, str]]:
    """Return ``(path, reason)`` for each corrupt bag dir and its stamp truth."""
    found: list[tuple[Path, str]] = []
    for bag_dir in sorted(results.glob("**/companion/*")):
        if not bag_dir.is_dir():
            continue
        reason = _corrupt_reason(bag_dir, include_open=include_open)
        if reason is None:
            continue
        found.append((bag_dir, reason))
        stamp = _session_stamp(bag_dir.name)
        if not stamp:
            continue
        run_dir = bag_dir.parent.parent
        truth = run_dir / f"truth_{stamp}.jsonl"
        if truth.is_file():
            found.append((truth, f"truth for corrupt bag ({reason})"))
    return _unique(found)


def _corrupt_reason(bag_dir: Path, *, include_open: bool) -> str | None:
    """Return a short reason when ``bag_dir`` cannot pass the analyze topic gate."""
    meta = bag_dir / "metadata.yaml"
    if not meta.is_file():
        if include_open:
            return "no metadata.yaml (open or incomplete)"
        return None
    if not any(bag_dir.glob("*.mcap")) and not any(bag_dir.glob("*.mcap.zstd")):
        return "no .mcap payload"
    try:
        topics = _topics_from_metadata(meta)
    except Exception as exc:
        return f"metadata unreadable: {exc}"
    missing = [topic for topic in CONSISTENCY_TOPICS if topic not in topics]
    if missing:
        return "missing " + ", ".join(missing)
    return None


def _topics_from_metadata(meta: Path) -> set[str]:
    """Topic names listed in a rosbag2 ``metadata.yaml``."""
    import yaml

    document = yaml.safe_load(meta.read_text())
    info = document["rosbag2_bagfile_information"]
    return {entry["topic_metadata"]["name"] for entry in info.get("topics_with_message_count", [])}


def _session_stamp(stem: str) -> str:
    """Leading ``YYYY-MM-DD_HH-MM-SS`` from a companion bag directory name."""
    parts = stem.split("_", 2)
    if len(parts) < 2:
        return ""
    date, time = parts[0], parts[1]
    if len(date) == 10 and date[4] == "-" and date[7] == "-" and len(time) == 8:
        return f"{date}_{time}"
    return ""


def _unique(items: list[tuple[Path, str]]) -> list[tuple[Path, str]]:
    """Drop duplicate paths, keeping the first reason."""
    seen: set[Path] = set()
    out: list[tuple[Path, str]] = []
    for path, reason in items:
        key = path.resolve()
        if key in seen:
            continue
        seen.add(key)
        out.append((path, reason))
    return out


def _report_and_delete(
    targets: list[tuple[Path, str]], *, yes: bool, what: str = "corrupt bags"
) -> int:
    """Print the dry-run or delete the collected paths."""
    if not targets:
        log.info("prune_bags: no %s", what)
        return 0

    mode = "DELETE" if yes else "dry-run"
    log.info("prune_bags: %s (%d path(s))", mode, len(targets))
    for path, reason in targets:
        kind = "dir" if path.is_dir() else "file"
        log.info("  %s  %s  (%s)", kind, path, reason)

    if not yes:
        log.info("prune_bags: re-run with --yes to delete")
        return 0

    for path, _reason in targets:
        if path.is_dir():
            shutil.rmtree(path)
        else:
            path.unlink()
    log.info("prune_bags: removed %d path(s)", len(targets))
    return 0


def _parse(argv: list[str] | None) -> argparse.Namespace:
    """Parse prune CLI arguments."""
    default_results = Path(__file__).resolve().parents[1] / "results"
    parser = argparse.ArgumentParser(
        description="Prune companion bags that fail the analyze topic gate."
    )
    parser.add_argument("--yes", action="store_true", help="actually delete (default is dry-run)")
    parser.add_argument(
        "--open",
        action="store_true",
        help="also remove open bags with no metadata.yaml (use after stop|down)",
    )
    parser.add_argument(
        "--stale",
        action="store_true",
        help="prune replay folders whose manifest predates the current schema (keeps bags)",
    )
    parser.add_argument("--results", type=Path, default=default_results, help="results root")
    return parser.parse_args(argv)


if __name__ == "__main__":
    raise SystemExit(main())
