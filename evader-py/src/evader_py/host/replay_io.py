"""Shared helpers for reading P1 replay folders across pool / simulate / grade."""

from __future__ import annotations

import json
from collections import defaultdict
from pathlib import Path
from typing import Any


def read_jsonl(path: Path) -> list[dict[str, Any]]:
    """Load newline-delimited JSON objects from ``path``."""
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def replay_id(replay_dir: Path) -> str:
    """Stable run id from ``manifest.json``, legacy ``source.json``, or the directory name."""
    manifest_path = replay_dir / "manifest.json"
    if manifest_path.is_file():
        rid = json.loads(manifest_path.read_text()).get("run_id")
        if rid:
            return str(rid)
    source_path = replay_dir / "source.json"
    if source_path.is_file():
        stamp = json.loads(source_path.read_text()).get("stamp")
        if stamp:
            return str(stamp)
    return replay_dir.name


def group_id_of(replay_dir: Path) -> str:
    """Return ``group_id`` from the run manifest.

    Raises ``ValueError`` when the manifest is missing or has no ``group_id``.
    """
    manifest_path = replay_dir / "manifest.json"
    if not manifest_path.is_file():
        raise ValueError(f"missing manifest.json in {replay_dir}")
    key = json.loads(manifest_path.read_text()).get("group_id")
    if not key:
        raise ValueError(f"manifest.json in {replay_dir} has no group_id")
    return str(key)


def split_by_group(replay_dirs: list[Path]) -> dict[str, list[Path]]:
    """Group replay directories by ``group_id``, sorted by key."""
    grouped: dict[str, list[Path]] = defaultdict(list)
    for rdir in replay_dirs:
        grouped[group_id_of(rdir)].append(rdir)
    return dict(sorted(grouped.items()))


def is_valid_replay(replay_dir: Path) -> bool:
    """True when ``replay_dir`` has the structured P1 contract and is not quarantined."""
    if not replay_dir.is_dir():
        return False
    if (replay_dir / "quarantine.json").is_file():
        return False
    return (
        (replay_dir / "manifest.json").is_file()
        and (replay_dir / "series" / "estimates.jsonl").is_file()
        and (replay_dir / "series" / "truth.jsonl").is_file()
    )


def list_valid_replays(runs_root: Path) -> list[Path]:
    """Sorted valid P1 replay folders under ``runs_root`` (usually ``analysis/runs``)."""
    if not runs_root.is_dir():
        return []
    return sorted(path for path in runs_root.iterdir() if is_valid_replay(path))


RUNS_ROOT = Path("sim/results/analysis/runs")


def describe_runs(runs_root: Path = RUNS_ROOT) -> str:
    """One line per valid run, oldest first: stamp, then scenario name."""
    return "\n".join(
        f"{path.name}  {replay_id(path).removeprefix(path.name + '_')}"
        for path in list_valid_replays(runs_root)
    )


def pick_run(stamp: str | None = None, runs_root: Path = RUNS_ROOT) -> Path:
    """``runs_root / stamp``, or the newest valid run when ``stamp`` is None."""
    if stamp:
        return runs_root / stamp
    runs = list_valid_replays(runs_root)
    if not runs:
        raise FileNotFoundError(f"no valid runs under {runs_root}")
    return runs[-1]


def bag_dir(replay_dir: Path) -> Path:
    """Bag folder that ``source.json`` names, relative to the repo root.

    The sim containers mount ``sim/results`` at ``/sim/results``.
    """
    path = json.loads((replay_dir / "source.json").read_text())["path"]
    return Path(path.removeprefix("/"))


def describe_stats(replay_dir: Path, *names: str) -> str:
    """``stats/models/<name>.json`` per name (``mission`` is ``stats/mission.json``).

    One ``key  value`` line per leaf; nested keys are joined with dots.
    """
    sections = []
    for name in names:
        rel = "stats/mission.json" if name == "mission" else f"stats/models/{name}.json"
        rows = _leaves(json.loads((replay_dir / rel).read_text()))
        width = max(len(key) for key, _ in rows)
        sections.append("\n".join([rel, *(f"  {key:<{width}}  {value}" for key, value in rows)]))
    return "\n\n".join(sections)


def _leaves(node: Any, prefix: str = "") -> list[tuple[str, str]]:
    if isinstance(node, dict):
        items = node.items()
    elif isinstance(node, list) and node:
        items = enumerate(node)
    else:
        text = f"{round(node, 9) + 0.0:.6g}" if isinstance(node, float) else str(node)
        return [(prefix, text)]
    return [row for key, child in items for row in _leaves(child, f"{prefix}.{key}".lstrip("."))]


def describe_bag(bag: Path) -> str:
    """Duration, then message count per topic, from the bag's ``metadata.yaml``."""
    import yaml

    info = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    topics = sorted(
        (entry["topic_metadata"]["name"], entry["message_count"])
        for entry in info["topics_with_message_count"]
    )
    seconds = info["duration"]["nanoseconds"] / 1e9
    head = f"{bag.name}: {seconds:.1f} s, {info['message_count']} messages"
    return "\n".join([head, *(f"{count:>8}  {name}" for name, count in topics)])


def describe_config(path: Path, *nodes: str) -> str:
    """The blocks of a ROS parameter file for ``nodes``, with their comments."""
    blocks = path.read_text().split("\n\n")
    return "\n\n".join(b for b in blocks if any(f"\n{n}:\n" in f"\n{b}\n" for n in nodes))
