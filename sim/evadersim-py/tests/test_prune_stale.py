"""``prune_bags.py --stale`` finds replay folders written by older manifest code."""

from __future__ import annotations

import importlib.util
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "evader-py" / "src"))

from evader_py.host.manifest import MANIFEST_SCHEMA, build_run_manifest  # noqa: E402

_SPEC = importlib.util.spec_from_file_location("prune_bags", ROOT / "sim/analysis/prune_bags.py")
assert _SPEC is not None and _SPEC.loader is not None
prune_bags = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(prune_bags)


def _run(runs: Path, name: str, manifest: dict | None, *, quarantined: bool = False) -> Path:
    run_dir = runs / name
    run_dir.mkdir(parents=True)
    if manifest is not None:
        (run_dir / "manifest.json").write_text(json.dumps(manifest))
    if quarantined:
        (run_dir / "quarantine.json").write_text(json.dumps({"status": 1, "reason": "x"}))
    return run_dir


def test_stale_lists_only_old_manifests(tmp_path: Path) -> None:
    """Old-key, old-schema and unreadable manifests are stale; current and quarantined are not."""
    runs = tmp_path / "analysis" / "runs"
    current = _run(runs, "current", build_run_manifest("current", {}))
    pre_schema_ok = _run(runs, "pre_schema_ok", {"cohort_id": "abc", "model": {}})
    renamed = _run(runs, "renamed", {"version_key": "abc", "model": {}})
    old_schema = _run(runs, "old_schema", {"schema": MANIFEST_SCHEMA - 1, "cohort_id": "a"})
    _run(runs, "quarantined", {"version_key": "abc"}, quarantined=True)
    _run(runs, "no_manifest", None)
    broken = runs / "broken"
    broken.mkdir()
    (broken / "manifest.json").write_text("{")

    found = dict(prune_bags._collect_stale(runs, MANIFEST_SCHEMA))

    assert set(found) == {renamed, old_schema, broken}
    assert current not in found and pre_schema_ok not in found


@pytest.mark.parametrize("yes", [False, True])
def test_stale_dry_run_keeps_and_yes_deletes(tmp_path: Path, yes: bool) -> None:
    """Dry run leaves the stale folder in place; ``--yes`` removes only it."""
    runs = tmp_path / "analysis" / "runs"
    stale = _run(runs, "renamed", {"version_key": "abc", "model": {}})
    keep = _run(runs, "current", build_run_manifest("current", {}))
    argv = ["--stale", "--results", str(tmp_path)] + (["--yes"] if yes else [])

    assert prune_bags.main(argv) == 0
    assert stale.exists() is not yes
    assert keep.exists()
