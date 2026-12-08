"""The ``evader`` command line: run folder lookup, argument rules, pruning.

Scoring over a root is covered by ``harness/test_version_groups.py``.
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from evader_py.cli import main
from evader_py.host.analyze.run_folder import find_run_inputs
from evader_py.host.manifest import MANIFEST_SCHEMA, build_run_manifest
from evader_py.host.prune import collect_corrupt, collect_stale


def _bag(run: Path, stamp: str, *, closed: bool = True) -> Path:
    bag_dir = run / "companion" / f"{stamp}_sim_session"
    bag_dir.mkdir(parents=True)
    (bag_dir / f"{stamp}_sim_session_0.mcap").write_bytes(b"")
    if closed:
        (bag_dir / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")
    return bag_dir


def test_run_folder_picks_stamp_bag_and_its_truth(tmp_path: Path) -> None:
    """``--stamp`` picks that bag and ``truth_<stamp>.jsonl``; open bags are ignored."""
    _bag(tmp_path, "2026-12-08_10-00-00")
    _bag(tmp_path, "2026-12-08_11-00-00", closed=False)
    (tmp_path / "truth_2026-12-08_10-00-00.jsonl").write_text("{}\n")
    (tmp_path / "truth.jsonl").write_text("{}\n")

    inputs, _ = find_run_inputs(tmp_path, "2026-12-08_10-00-00")
    assert inputs is not None
    assert inputs.stamp == "2026-12-08_10-00-00"
    assert inputs.truth == tmp_path / "truth_2026-12-08_10-00-00.jsonl"

    newest, _ = find_run_inputs(tmp_path)
    assert newest is not None and newest.bag.parent.name.startswith("2026-12-08_10-00-00")

    missing, reason = find_run_inputs(tmp_path, "2026-12-08_11-00-00")
    assert missing is None and "no closed bag" in reason


def test_analyze_run_with_nothing_to_analyze_exits_zero(tmp_path: Path) -> None:
    """A run with no closed bag (smoke runs record nothing) is not an error."""
    (tmp_path / "run" / "companion").mkdir(parents=True)
    argv = ["analyze", "--root", str(tmp_path / "analysis"), "--run", str(tmp_path / "run")]
    assert main(argv) == 0
    assert not (tmp_path / "analysis").exists()


def test_analyze_needs_root_or_out(tmp_path: Path) -> None:
    """Without ``--root`` or ``--out`` there is nowhere to write."""
    with pytest.raises(SystemExit):
        main(["analyze", "--bag", str(tmp_path / "x.mcap")])


def test_score_without_runs_fails(tmp_path: Path) -> None:
    """No analyzed runs is an error for scoring."""
    assert main(["score", "--root", str(tmp_path)]) == 1


def _run(runs: Path, name: str, manifest: dict | None, *, quarantined: bool = False) -> Path:
    run_dir = runs / name
    run_dir.mkdir(parents=True)
    if manifest is not None:
        (run_dir / "manifest.json").write_text(json.dumps(manifest))
    if quarantined:
        (run_dir / "quarantine.json").write_text(json.dumps({"status": 1, "reason": "x"}))
    return run_dir


def test_stale_lists_only_old_manifests(tmp_path: Path) -> None:
    """Old-schema, schema-less and unreadable manifests are stale; current and quarantined are not."""
    runs = tmp_path / "runs"
    current = _run(runs, "current", build_run_manifest("current", {}))
    no_schema = _run(runs, "no_schema", {"cohort_id": "abc", "model": {}})
    old_schema = _run(runs, "old_schema", {"schema": MANIFEST_SCHEMA - 1, "cohort_id": "a"})
    _run(runs, "quarantined", {"cohort_id": "abc"}, quarantined=True)
    _run(runs, "no_manifest", None)
    broken = runs / "broken"
    broken.mkdir()
    (broken / "manifest.json").write_text("{")

    found = dict(collect_stale(runs))
    assert set(found) == {no_schema, old_schema, broken}
    assert current not in found


@pytest.mark.parametrize("yes", [False, True])
def test_prune_stale_dry_run_keeps_and_yes_deletes(tmp_path: Path, yes: bool) -> None:
    """Dry run leaves the stale folder in place; ``--yes`` removes only it."""
    runs = tmp_path / "runs"
    stale = _run(runs, "old", {"cohort_id": "abc", "model": {}})
    keep = _run(runs, "current", build_run_manifest("current", {}))
    assert main(["prune", "stale", "--root", str(tmp_path)] + (["--yes"] if yes else [])) == 0
    assert stale.exists() is not yes
    assert keep.exists()


def test_prune_bags_finds_bag_without_topics_and_its_truth(tmp_path: Path) -> None:
    """A closed bag missing the gate topics goes, with its stamp truth; open bags stay."""
    run = tmp_path / "track" / "case"
    bad = _bag(run, "2026-12-08_10-00-00")
    _bag(run, "2026-12-08_11-00-00", closed=False)
    truth = run / "truth_2026-12-08_10-00-00.jsonl"
    truth.write_text("{}\n")
    found = dict(collect_corrupt(tmp_path, include_open=False))
    assert set(found) == {bad, truth}
