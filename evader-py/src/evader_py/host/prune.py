"""Find bags that cannot pass the analyze topic gate, and runs written by old manifest code.

A bag directory under ``runs/<id>/<id>/`` or ``**/companion/<stamp>/`` is corrupt when it has no
``.mcap`` / ``.mcap.zstd`` payload, its metadata is unreadable, or its metadata
omits any ``CONSISTENCY_TOPICS`` entry. Open bags (no ``metadata.yaml``) count
only with ``include_open``, so a live recorder is not deleted. A corrupt bag
takes its stamp-matched ``truth_<stamp>.jsonl`` with it.

A run folder under ``runs/`` is stale when its ``manifest.json`` has a ``schema``
other than ``MANIFEST_SCHEMA``, or none. Quarantined folders are left alone.
"""

from __future__ import annotations

import json
import logging
import shutil
from pathlib import Path

import yaml

from evader_py.host.analyze.companion_bag_reader import CONSISTENCY_TOPICS
from evader_py.host.manifest import MANIFEST_SCHEMA

log = logging.getLogger(__name__)


def collect_stale(runs: Path, schema: int = MANIFEST_SCHEMA) -> list[tuple[Path, str]]:
    """``(path, reason)`` for each run folder with an out-of-date manifest."""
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
    try:
        data = json.loads(manifest.read_text())
    except (OSError, json.JSONDecodeError) as exc:
        return f"manifest unreadable: {exc}"
    if not isinstance(data, dict):
        return "manifest is not an object"
    if data.get("schema") != schema:
        return f"manifest schema {data.get('schema')} (current {schema})"
    return None


def collect_corrupt(results: Path, *, include_open: bool) -> list[tuple[Path, str]]:
    """``(path, reason)`` for each corrupt bag directory and its stamp truth file."""
    found: list[tuple[Path, str]] = []
    seen: set[Path] = set()
    for bag_dir in _bag_dirs(results):
        reason = _corrupt_reason(bag_dir, include_open=include_open)
        if reason is None:
            continue
        found.append((bag_dir, reason))
        _attach_truth(bag_dir, reason, found, seen)
    return found


def _bag_dirs(results: Path) -> list[Path]:
    """Closed-bag candidates: a direct child of ``runs/<id>/``, and legacy ``companion/<stamp>/``."""
    found: list[Path] = []
    runs = results / "runs"
    if runs.is_dir():
        for run_dir in sorted(p for p in runs.iterdir() if p.is_dir()):
            for child in run_dir.iterdir():
                if not child.is_dir():
                    continue
                if child.name == run_dir.name or (child / "metadata.yaml").is_file():
                    found.append(child)
    found.extend(bag for bag in results.glob("**/companion/*") if bag.is_dir())
    return found


def _attach_truth(
    bag_dir: Path, reason: str, found: list[tuple[Path, str]], seen: set[Path]
) -> None:
    names = [bag_dir.name]
    leading = _leading_stamp(bag_dir.name)
    if leading and leading not in names:
        names.insert(0, leading)
    for name in names:
        for base in (bag_dir.parent, bag_dir.parent.parent):
            truth = base / f"truth_{name}.jsonl"
            if truth.is_file() and truth not in seen:
                seen.add(truth)
                found.append((truth, f"truth for corrupt bag ({reason})"))
                return


def _leading_stamp(name: str) -> str:
    """Leading ``YYYY-MM-DD_HH-MM-SS`` of a bag directory name, or ``""``."""
    parts = name.split("_", 2)
    if (
        len(parts) >= 2
        and len(parts[0]) == 10
        and parts[0][4] == parts[0][7] == "-"
        and len(parts[1]) == 8
    ):
        return f"{parts[0]}_{parts[1]}"
    return ""


def _corrupt_reason(bag_dir: Path, *, include_open: bool) -> str | None:
    meta = bag_dir / "metadata.yaml"
    if not meta.is_file():
        return "no metadata.yaml (open or incomplete)" if include_open else None
    if not any(bag_dir.glob("*.mcap")) and not any(bag_dir.glob("*.mcap.zstd")):
        return "no .mcap payload"
    try:
        info = yaml.safe_load(meta.read_text())["rosbag2_bagfile_information"]
        topics = {e["topic_metadata"]["name"] for e in info.get("topics_with_message_count", [])}
    except Exception as exc:
        return f"metadata unreadable: {exc}"
    missing = [topic for topic in CONSISTENCY_TOPICS if topic not in topics]
    return "missing " + ", ".join(missing) if missing else None


def report_and_delete(targets: list[tuple[Path, str]], *, yes: bool, what: str) -> int:
    """Log the dry run, or delete the collected paths with ``yes``."""
    if not targets:
        log.info("prune: no %s", what)
        return 0
    log.info("prune: %s %s (%d path(s))", "DELETE" if yes else "dry-run", what, len(targets))
    for path, reason in targets:
        log.info("  %s  %s  (%s)", "dir" if path.is_dir() else "file", path, reason)
    if not yes:
        log.info("prune: re-run with --yes to delete")
        return 0
    for path, _reason in targets:
        if path.is_dir():
            shutil.rmtree(path)
        else:
            path.unlink()
    log.info("prune: removed %d path(s)", len(targets))
    return 0
