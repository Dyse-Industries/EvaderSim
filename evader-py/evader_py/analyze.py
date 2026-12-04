#!/usr/bin/env python
"""Analyze one bag: the filter and the follow law, written to one folder.

    python -m evader_py.analyze path/to/bag.mcap
    python -m evader_py.analyze path/to/bag.mcap --params path/to/override.yaml
    python -m evader_py.analyze path/to/bag.mcap --params path/to/override.yaml --truth path/to/truth.jsonl

Parameters come from the bag. ``--params`` replaces only the keys in that file.
``--truth`` is the only truth source when it is set. With no flag, truth comes
from the bag, else from ``truth_<stamp>.jsonl`` beside that bag, else from
``truth.jsonl`` beside that bag, else none. None still runs both replays.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import yaml

from evader_py.analyze_bag import CONSISTENCY_TOPICS, open_record, session_stamp
from evader_py.analyze_out import Folder, write_fail, write_ok
from evader_py.analyze_replay import (
    join_consistency,
    join_tracking,
    replay_consistency,
    replay_tracking,
)
from evader_py.follow import FollowGains
from evader_py.rc import RcChannel

CONSISTENCY_KEYS = (
    "process_dt_s",
    "beacon_height_m",
    "gate_px",
    "initial_std",
    "lost_after_s",
    "steer_channel",
    "throttle_channel",
    "steer_rc",
    "throttle_rc",
    "steering_reversed_when_reversing",
)
TRACKING_KEYS = (
    "follow.kp",
    "follow.kff",
    "follow.kz",
    "follow.height_m",
    "follow.v_max",
    "follow.vz_max",
    "follow.k_yaw",
    "follow.yaw_rate_max",
    "follow.trail_m",
)
_PREFERRED = ("ugv_estimator", "position_controller", "goal_server")
_KEYS = CONSISTENCY_KEYS + TRACKING_KEYS


class Stop(Exception):
    """A data check failed. The run writes its report and does not continue."""

    def __init__(self, check: str, detail: str) -> None:
        """Record the check that failed and the detail the report prints."""
        super().__init__(detail)
        self.check = check
        self.detail = detail


def execute(
    bag: str | Path,
    params_path: str | Path | None = None,
    truth_path: str | Path | None = None,
    out: str | Path | None = None,
) -> int:
    """Run the filter and the follow law. Returns 0 when the folder was written, 1 on a failed check."""
    path = Path(bag)
    dest = Path(out) if out is not None else analysis_root() / path.stem
    overlay = Path(params_path) if params_path is not None else None
    truth_file = Path(truth_path) if truth_path is not None else None
    folder = Folder(dest, path, [])
    data = _step_open(folder)
    if data is None:
        return 1
    if not _step_topics(folder, data):
        return 1
    if not _step_params(folder, data, overlay):
        return 1
    if not _step_truth(folder, data, truth_file):
        return 1
    if not _step_replay(folder, data):
        return 1
    write_ok(folder)
    return 0


def analysis_root() -> Path:
    """``sim/results/analysis`` when this tree has that layout, otherwise the working directory."""
    starts = [Path.cwd(), Path(__file__).resolve()]
    for start in starts:
        for parent in (start, *start.parents):
            if (parent / "evader-py" / "evader_py").is_dir() and (parent / "sim").is_dir():
                return parent / "sim" / "results" / "analysis"
    return Path.cwd()


def main(argv: list[str] | None = None) -> int:
    """The command line. ``--out`` replaces the default results folder."""
    parser = argparse.ArgumentParser(
        prog="python -m evader_py.analyze",
        description="Replay a bag and write the analysis folder",
    )
    parser.add_argument("bag")
    parser.add_argument("--params", help="yaml overlay; replaces only the keys it contains")
    parser.add_argument("--truth", help="truth jsonl; the only truth source when set")
    parser.add_argument("--out", help="output folder, replaced on each run")
    args = parser.parse_args(argv)
    return execute(args.bag, args.params, args.truth, args.out)


def _step_open(folder: Folder) -> dict | None:
    try:
        data = open_record(folder.bag)
    except Exception as exc:
        _stop(folder, "bag opened", str(exc))
        return None
    folder.checks.append(("bag opened", "PASS", data["read"]))
    return data


def _step_topics(folder: Folder, data: dict) -> bool:
    missing = [topic for topic in CONSISTENCY_TOPICS if topic not in data["topics"]]
    if missing:
        _stop(folder, "topics present", "missing " + ", ".join(missing))
        return False
    folder.checks.append(("topics present", "PASS", ""))
    return True


def _step_params(folder: Folder, data: dict, overlay: Path | None) -> bool:
    try:
        params, origins, unused = _resolve_params(data["params"], overlay)
    except Stop as stop:
        _stop(folder, stop.check, stop.detail)
        return False
    folder.params = params
    folder.origins = origins
    folder.unused = unused
    folder.checks.append(("parameters resolved", "PASS", ""))
    return True


def _step_truth(folder: Folder, data: dict, truth_file: Path | None) -> bool:
    try:
        folder.truth = _resolve_truth(folder.bag, data, truth_file)
    except Stop as stop:
        _stop(folder, stop.check, stop.detail)
        return False
    return True


def _step_replay(folder: Folder, data: dict) -> bool:
    data.pop("truth", None)
    try:
        folder.record = replay_consistency(data, folder.params)
        folder.track = replay_tracking(data, folder.params)
        rows = folder.truth["rows"] if folder.truth else None
        if rows is not None:
            folder.joined = join_consistency(folder.record, rows)
            folder.track_joined = join_tracking(folder.track, rows)
    except Exception as exc:
        _stop(folder, "replay", str(exc))
        return False
    return True


def _stop(folder: Folder, check: str, detail: str) -> None:
    folder.checks.append((check, "FAIL", detail))
    write_fail(folder)


def _resolve_params(
    events: list[dict], overlay: Path | None
) -> tuple[dict[str, object], dict[str, str], list[str]]:
    """Bag values, then the yaml keys. A yaml that does not read is not replaced by the bag."""
    values = _bag_parameters(events)
    origins = dict.fromkeys(values, "bag")
    unused: list[str] = []
    if overlay is not None:
        laid = _read_overlay(overlay)
        unused = sorted(key for key in laid if key not in _KEYS)
        for key, value in laid.items():
            values[key] = value
            origins[key] = "yaml"
    coerced, problems = _coerce(values)
    if problems:
        raise Stop("parameters resolved", problems)
    return coerced, {key: origins.get(key, "bag") for key in _KEYS}, unused


def _bag_parameters(events: list[dict]) -> dict:
    preferred: dict = {}
    other: dict = {}
    for event in events:
        node = str(event.get("node", ""))
        bucket = preferred if any(name in node for name in _PREFERRED) else other
        bucket[str(event["name"])] = event["value"]
    merged = dict(other)
    merged.update(preferred)
    return merged


def _read_overlay(path: Path) -> dict:
    try:
        document = yaml.safe_load(path.read_text())
    except (OSError, yaml.YAMLError) as exc:
        raise Stop("parameters resolved", f"parameter file does not read: {exc}") from exc
    if not isinstance(document, dict):
        raise Stop("parameters resolved", "parameter file does not read: expected a mapping")
    return _flatten(document)


def _flatten(document: dict, prefix: str = "") -> dict:
    flat: dict = {}
    for key, value in document.items():
        if not isinstance(key, str):
            raise Stop("parameters resolved", "parameter file does not read: keys must be names")
        name = f"{prefix}.{key}" if prefix else key
        if isinstance(value, dict):
            flat.update(_flatten(value, name))
        else:
            flat[name] = value
    return flat


def _coerce(values: dict) -> tuple[dict, str]:
    missing = [key for key in _KEYS if key not in values]
    bad: list[str] = []
    coerced: dict = {}
    for key in _KEYS:
        if key not in values:
            continue
        value = _usable(key, values[key])
        if value is None:
            bad.append(key)
        else:
            coerced[key] = value
    problem = _gains_problem(coerced) if not missing and not bad else ""
    if not missing and not bad and not problem:
        return coerced, ""
    parts = []
    if missing:
        parts.append("missing " + ", ".join(missing))
    if bad:
        parts.append("unusable " + ", ".join(bad))
    if problem:
        parts.append(problem)
    return coerced, "; ".join(parts)


def _gains_problem(coerced: dict) -> str:
    trail = coerced["follow.trail_m"]
    pairs = tuple((float(trail[i]), float(trail[i + 1])) for i in range(0, len(trail), 2))
    try:
        FollowGains(
            kp=coerced["follow.kp"],
            kff=coerced["follow.kff"],
            kz=coerced["follow.kz"],
            height_m=coerced["follow.height_m"],
            v_max=coerced["follow.v_max"],
            vz_max=coerced["follow.vz_max"],
            k_yaw=coerced["follow.k_yaw"],
            yaw_rate_max=coerced["follow.yaw_rate_max"],
            trail=pairs,
        )
    except ValueError as exc:
        return f"unusable follow gains: {exc}"
    return ""


def _usable(key: str, value: object) -> object:
    if key in ("steer_channel", "throttle_channel"):
        return _channel(value)
    if key in ("steer_rc", "throttle_rc"):
        return _rc(value)
    if key == "initial_std":
        return _numbers(value, 4, lower=0.0)
    if key == "follow.trail_m":
        return _trail(value)
    if key == "steering_reversed_when_reversing":
        return value if isinstance(value, bool) else None
    return _scalar(key, value)


def _scalar(key: str, value: object) -> float | None:
    number = _finite(value)
    if number is None:
        return None
    if key in ("process_dt_s", "gate_px") and number <= 0.0:
        return None
    if key == "lost_after_s" and number < 0.0:
        return None
    return number


def _finite(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) else None


def _channel(value: object) -> int | None:
    number = _whole(value)
    if number is None or number < 1:
        return None
    return number


def _whole(value: object) -> int | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, int):
        return value
    if isinstance(value, float) and value.is_integer():
        return int(value)
    return None


def _numbers(value: object, count: int, lower: float | None = None) -> list[float] | None:
    if not isinstance(value, (list, tuple)) or len(value) != count:
        return None
    out = []
    for item in value:
        number = _finite(item)
        if number is None or (lower is not None and number < lower):
            return None
        out.append(number)
    return out


def _rc(value: object) -> list[int] | None:
    if not isinstance(value, (list, tuple)) or len(value) != 4:
        return None
    numbers = [_whole(item) for item in value]
    if any(item is None for item in numbers):
        return None
    try:
        RcChannel(*numbers)
    except (TypeError, ValueError):
        return None
    return [int(item) for item in numbers]


def _trail(value: object) -> list[float] | None:
    if not isinstance(value, (list, tuple)) or len(value) < 2 or len(value) % 2:
        return None
    out = []
    for item in value:
        number = _finite(item)
        if number is None:
            return None
        out.append(number)
    return out


def _resolve_truth(bag: Path, data: dict, truth_file: Path | None) -> dict:
    """The held truth. A file that was named and does not read is not replaced."""
    if truth_file is not None:
        rows = _read_truth(truth_file)
        return {"rows": rows, "origin": "file", "path": str(truth_file)}
    bag_rows = data.get("truth") or []
    if bag_rows:
        kept = [row for row in bag_rows if _truth_row(row)]
        if not kept:
            raise Stop("truth file", "truth in the bag does not read")
        return {"rows": kept, "origin": "bag", "path": None}
    for candidate in _siblings(bag):
        if not candidate.is_file():
            continue
        rows = _read_truth(candidate)
        return {"rows": rows, "origin": "sibling", "path": str(candidate)}
    return {"rows": None, "origin": "none", "path": None}


def _siblings(bag: Path) -> tuple[Path, Path]:
    stamp = session_stamp(bag.stem)
    return (bag.parent / f"truth_{stamp}.jsonl", bag.parent / "truth.jsonl")


def _read_truth(path: Path) -> list[dict]:
    try:
        text = path.read_text()
        rows = [
            json_row for line in text.splitlines() if (json_row := _truth_line(line)) is not None
        ]
    except (OSError, ValueError) as exc:
        raise Stop("truth file", f"{path} does not read: {exc}") from exc
    if not rows:
        raise Stop("truth file", f"{path} does not read: no truth rows")
    return rows


def _truth_line(line: str) -> dict | None:
    if not line.strip():
        return None

    row = json.loads(line)
    if not isinstance(row, dict):
        raise ValueError("truth row is not an object")
    row.pop("kind", None)
    if not _truth_row(row):
        return None
    return row


def _truth_row(row: dict) -> bool:
    try:
        float(row["sim_time"])
        for body in (row["car"], row["iris"]):
            for key in ("n", "e", "d", "yaw_ned", "roll_enu", "pitch_enu"):
                float(body[key])
    except (KeyError, TypeError, ValueError):
        return False
    return True


if __name__ == "__main__":
    raise SystemExit(main())
