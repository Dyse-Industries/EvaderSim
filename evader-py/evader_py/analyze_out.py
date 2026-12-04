#!/usr/bin/env python
"""The analysis folder: source id, truth extract, plots, replay page, and the report.

A failed check writes ``source.json`` and ``report.md`` only. A finished replay
writes those plus ``truth.jsonl`` when truth was held, ``plan.png``,
``traces.png``, and ``replay.html``.
"""

from __future__ import annotations

import json
import math
import shutil
import tempfile
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from evader_py import consistency
from evader_py.analyze_replay import body_at

_POSE = ("X", "Y", "phi")


@dataclass
class Folder:
    """What one run is allowed to write. The filter and the follow law share it."""

    dest: Path
    bag: Path
    checks: list[tuple[str, str, str]]
    params: dict | None = None
    origins: dict | None = None
    unused: list[str] = field(default_factory=list)
    truth: dict | None = None
    record: dict | None = None
    joined: dict | None = None
    track: dict | None = None
    track_joined: dict | None = None


def write_fail(folder: Folder) -> None:
    """Replace the output folder with the failure note."""
    _reset(folder.dest)
    _source(folder)
    (folder.dest / "report.md").write_text(_report(folder))


def write_ok(folder: Folder) -> None:
    """Replace the output folder with the full artifact set."""
    _reset(folder.dest)
    _source(folder)
    if folder.truth and folder.truth["rows"]:
        lines = [json.dumps(row) + "\n" for row in folder.truth["rows"]]
        (folder.dest / "truth.jsonl").write_text("".join(lines))
    _plots(folder)
    (folder.dest / "replay.html").write_text(_page(folder))
    (folder.dest / "report.md").write_text(_report(folder))


def _reset(dest: Path) -> None:
    if dest.exists():
        shutil.rmtree(dest)
    dest.mkdir(parents=True)


def _source(folder: Folder) -> None:
    from evader_py.analyze_bag import session_stamp

    payload = {
        "path": str(folder.bag),
        "name": folder.bag.name,
        "stamp": session_stamp(folder.bag.stem),
    }
    (folder.dest / "source.json").write_text(json.dumps(payload, indent=2) + "\n")


def _report(folder: Folder) -> str:
    lines = [f"# {folder.bag.stem}", "", f"Bag: `{folder.bag.name}`", f"Path: `{folder.bag}`", ""]
    lines.extend(_checks(folder.checks))
    lines.extend(_parameters(folder))
    lines.extend(_truth(folder.truth))
    if folder.record is not None:
        lines.extend(["## Consistency", ""])
        lines.extend(_consistency_lines(folder.record, folder.joined))
        lines.append("")
        lines.extend(["## Tracking", ""])
        lines.extend(_tracking_lines(folder.track, folder.track_joined))
        lines.extend(
            [
                "",
                "## Plots",
                "",
                "- [plan](plan.png)",
                "- [traces](traces.png)",
                "- [tracking](tracking.png)",
                "",
            ]
        )
    return "\n".join(lines)


def _checks(checks: list[tuple[str, str, str]]) -> list[str]:
    lines = ["## Checks", ""]
    for name, status, detail in checks:
        suffix = f". {detail}" if detail else ""
        lines.append(f"- {name}: {status}{suffix}")
    lines.append("")
    return lines


def _parameters(folder: Folder) -> list[str]:
    if not folder.origins:
        return []
    lines = ["## Parameters", "", "| Key | Value | Source |", "| :--- | :--- | :--- |"]
    for key, origin in folder.origins.items():
        lines.append(f"| `{key}` | {_num(folder.params[key])} | {origin} |")
    if folder.unused:
        lines.extend(
            [
                "",
                "Unused keys in the parameter file: "
                + ", ".join(f"`{key}`" for key in folder.unused),
            ]
        )
    lines.append("")
    return lines


def _truth(truth: dict | None) -> list[str]:
    if truth is None:
        return []
    if truth["origin"] == "none":
        where = "none"
    elif truth["origin"] == "bag":
        where = "bag extract"
    else:
        where = f"{truth['origin']} `{truth['path']}`"
    return ["## Truth", "", where, ""]


def _consistency_lines(record: dict, joined: dict | None) -> list[str]:
    odom = record["odom"]
    lines = [
        f"- steps: {len(record['rows'])}",
        f"- observations with no camera pose: {record['skipped_pose']}",
        f"- lock losses: {record['losses']}",
        (
            f"- recorded odom: {odom['matched']} of {odom['published']} stamps, "
            f"median position difference {_num(odom['median_m'])} m, "
            f"median heading difference {_num(odom['median_yaw_rad'])} rad"
        ),
    ]
    nis = None if joined is None else joined.get("nis")
    if nis is None:
        nis = _nis_of(record["rows"])
    if nis is not None:
        lines.append(
            f"- NIS median per degree of freedom: {_num(_median(nis['per_dof']))}, "
            f"fraction inside the band {_num(nis['fraction_inside'])}"
        )
    if joined and joined.get("nees") is not None:
        nees = joined["nees"]
        lines.append(
            f"- NEES median per degree of freedom: {_num(_median(nees['per_dof']))}, "
            f"fraction inside the band {_num(nees['fraction_inside'])}"
        )
        truth = joined.get("truth") or {}
        lines.append(
            f"- position median {_num(truth.get('position_median_m'))} m, "
            f"position rms {_num(truth.get('position_rms_m'))} m, "
            f"heading rms {_num(truth.get('heading_rms_rad'))} rad"
        )
        lines.append("")
        lines.append(
            "NEES and NIS are numbers. The chi-square band is drawn on the traces. It is not a pass line."
        )
    else:
        lines.append("")
        lines.append("Truth was not joined. No cutoff is applied to the numbers above.")
    return lines


def _tracking_lines(record: dict | None, joined: dict | None) -> list[str]:
    rows = [] if joined is None else joined.get("joined") or []
    lines = [f"- steps: {0 if record is None else len(record['rows'])}"]
    if rows:
        lines.append(
            f"- command toward the setpoint, horizontal: {_num(_toward(rows, 'toward_horizontal'))}"
        )
        lines.append(
            f"- command toward the setpoint, vertical: {_num(_toward(rows, 'toward_vertical'))}"
        )
        lines.append(f"- speed cap fraction: {_num(_fraction(rows, 'speed_capped'))}")
        lines.append(f"- vertical cap fraction: {_num(_fraction(rows, 'vertical_capped'))}")
    stats = None if joined is None else joined.get("stats")
    if stats is not None:
        lines.append(f"- horizontal error rms: {_num(stats['horizontal_error_rms_m'])} m")
        lines.append(f"- horizontal error median: {_num(stats['horizontal_error_median_m'])} m")
        lines.append(f"- vertical error rms: {_num(stats['vertical_error_rms_m'])} m")
        lines.append("")
        lines.append(
            "Tracking error is a number. No cutoff is applied. Residual is not a bag quantity."
        )
    else:
        lines.append("")
        lines.append("Truth was not joined. No cutoff is applied to the numbers above.")
    return lines


def _nis_of(rows: list[dict]) -> dict | None:
    if not rows:
        return None
    nis = np.array([math.nan if row["nis"] is None else row["nis"] for row in rows], float)
    dof = np.array([row["nis_dof"] for row in rows], float)
    if not np.isfinite(nis).any():
        return None
    return consistency.summarize(nis.reshape(1, -1), dof.reshape(1, -1))


def _median(values: object) -> float | None:
    finite = np.asarray(values, float)
    finite = finite[np.isfinite(finite)]
    if finite.size == 0:
        return None
    return float(np.median(finite))


def _toward(rows: list[dict], key: str) -> float | None:
    flags = [row[key] for row in rows if row[key]]
    if not flags:
        return None
    return sum(flag > 0 for flag in flags) / len(flags)


def _fraction(rows: list[dict], key: str) -> float | None:
    if not rows:
        return None
    return sum(bool(row[key]) for row in rows) / len(rows)


def _num(value: object) -> str:
    if isinstance(value, (list, tuple)):
        return "[" + ", ".join(_num(item) for item in value) + "]"
    if isinstance(value, bool) or value is None:
        return str(value).lower() if isinstance(value, bool) else "none"
    try:
        number = float(value)
    except (TypeError, ValueError):
        return str(value)
    if not math.isfinite(number):
        return "none"
    return f"{number:.4g}"


def _plots(folder: Folder) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    _plan(plt, folder)
    _traces(plt, folder)
    _tracking_plot(plt, folder)
    plt.close("all")


def _plan(plt: object, folder: Folder) -> None:
    fig, ax = plt.subplots(figsize=(6, 5))
    _plan_filter(ax, folder.record, folder.joined)
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("east (m)")
    ax.set_ylabel("north (m)")
    if ax.get_legend_handles_labels()[0]:
        ax.legend(loc="best", fontsize=8)
    fig.tight_layout()
    fig.savefig(folder.dest / "plan.png", dpi=120)
    plt.close(fig)


def _plan_filter(ax: object, record: dict, joined: dict | None) -> None:
    rows = record["rows"]
    if not rows:
        ax.set_title("no steps")
        return
    mean = np.asarray([row["mean"] for row in rows], float)
    ax.plot(mean[:, 0], mean[:, 1], color="C1", label="filter mean")
    if joined and joined.get("truth_table") is not None:
        truth = joined["truth_table"]
        ax.plot(truth["X"], truth["Y"], color="C2", label="truth car")
    ax.set_title("plan")


def _traces(plt: object, folder: Folder) -> None:
    fig, axes = plt.subplots(2, 1, figsize=(6, 5), sharex=True)
    _trace_filter(axes, folder.record, folder.joined)
    fig.tight_layout()
    fig.savefig(folder.dest / "traces.png", dpi=120)
    plt.close(fig)


def _trace_filter(axes: object, record: dict, joined: dict | None) -> None:
    nis = _nis_of(record["rows"])
    _band(axes[0], None if nis is None else nis, "NIS per degree of freedom")
    nees = None if joined is None else joined.get("nees")
    _band(axes[1], nees, "NEES per degree of freedom")


def _band(ax: object, summary: dict | None, title: str) -> None:
    ax.set_title(title)
    if summary is None:
        ax.text(0.5, 0.5, "none", ha="center", va="center", transform=ax.transAxes)
        return
    step = np.arange(len(summary["per_dof"]))
    ax.plot(step, summary["per_dof"], color="C0")
    ax.fill_between(step, summary["band_low_per_dof"], summary["band_high_per_dof"], alpha=0.2)
    ax.set_ylabel("per dof")


def _tracking_plot(plt: object, folder: Folder) -> None:
    fig, axes = plt.subplots(2, 1, figsize=(6, 5), sharex=True)
    _trace_follow(axes, folder.track, folder.track_joined)
    fig.tight_layout()
    fig.savefig(folder.dest / "tracking.png", dpi=120)
    plt.close(fig)


def _trace_follow(axes: object, record: dict | None, joined: dict | None) -> None:
    rows = [] if record is None else record["rows"]
    t = [row["t"] for row in rows]
    command = np.asarray([row["command"] for row in rows], float) if rows else np.zeros((0, 4))
    axes[0].set_title("command")
    if len(command):
        axes[0].plot(t, command[:, 0], label="vx")
        axes[0].plot(t, command[:, 1], label="vy")
        axes[0].plot(t, command[:, 2], label="vz")
        axes[0].legend(fontsize=8)
    stats = None if joined is None else joined.get("stats")
    axes[1].set_title("horizontal error (m)")
    if stats is None:
        axes[1].text(0.5, 0.5, "none", ha="center", va="center", transform=axes[1].transAxes)
        return
    axes[1].plot(stats["t"], stats["horizontal_error_m"], color="C0")


def _page(folder: Folder) -> str:
    page = _filter_page(folder)
    if page is None:
        return (
            "<!doctype html><html lang='en'><head><meta charset='utf-8'>"
            f"<title>{folder.bag.stem}</title></head><body>"
            f"<h1>{folder.bag.stem}</h1><p>{folder.bag.name}</p></body></html>"
        )
    return page


def _filter_page(folder: Folder) -> str | None:
    """The 3D page when at least two steps sit inside the truth window."""
    kept = _kept(folder.record, folder.joined)
    if len(kept) < 2:
        return None
    try:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            _seed(root, folder, kept)
            from evader_py.replay import write_replay

            write_replay(str(root))
            return (root / "replay.html").read_text()
    except (OSError, ValueError, KeyError):
        return None


def _kept(record: dict | None, joined: dict | None) -> list[tuple[dict, float]]:
    if record is None or joined is None or joined.get("nees_value") is None:
        return []
    inside = joined.get("inside")
    if inside is None:
        return []
    values = joined["nees_value"]
    return [
        (row, float(values[i]))
        for i, row in enumerate(record["rows"])
        if inside[i] and math.isfinite(values[i])
    ]


def _seed(root: Path, folder: Folder, kept: list[tuple[dict, float]]) -> None:
    truth = folder.joined["truth_table"]
    estimates, labels, commands, joined_rows, nees = [], [], [], [], []
    for row, value in kept:
        estimates.append(_estimate(row))
        labels.append(_label(row, truth))
        commands.append(_command(row, folder.record["cmd"], _setpoints(folder)))
        joined_rows.append(_joined_row(row, value))
        nees.append(value)
    _jsonl(root / "seed_000" / "filter" / "estimates.jsonl", estimates)
    _jsonl(root / "seed_000" / "harness" / "truth.jsonl", labels)
    _jsonl(root / "seed_000" / "user" / "commands.jsonl", commands)
    _jsonl(root / "seed_000" / "joined.jsonl", joined_rows)
    _manifest(root, folder, kept, labels, nees)


def _estimate(row: dict) -> dict:
    return {
        "t": row["t"],
        "command": row["command"],
        "names": list(_POSE),
        "started": bool(row["started"]),
        "mean": row["mean"][:3],
        "covariance": [line[:3] for line in row["cov"][:3]],
        "camera_position": row["camera_position"],
        "camera_rotation": row["camera_rotation"],
        "measured_px": row["measured_px"],
        "predicted_px": row["predicted_px"],
        "predicted_led": row["predicted_led"],
        "pairs": row["pairs"],
        "nis": row["nis"],
        "nis_dof": row["nis_dof"],
    }


def _label(row: dict, truth: dict) -> dict:
    plant, rotation, tilt = body_at(truth, row["t"])
    pose = [float(np.interp(row["t"], truth["t"], truth[name])) for name in _POSE]
    src, _wrong = _centroid_source(row)
    return {
        "t": row["t"],
        "names": list(_POSE),
        "state": pose,
        "centroid_led": src,
        "quad_position": plant,
        "quad_rotation": rotation,
        "quad_tilt_rad": tilt,
    }


def _setpoints(folder: Folder) -> dict[int, list]:
    """Viewing setpoint of the follow law at each car-estimate stamp."""
    rows = [] if folder.track is None else folder.track["rows"]
    return {int(row["t_ns"]): row["setpoint"] for row in rows}


def _command(row: dict, cmds: list[dict], setpoints: dict[int, list]) -> dict:
    uvw = [0.0, 0.0, 0.0, 0.0]
    for sample in cmds:
        if sample["t_ns"] > row["t_ns"]:
            break
        uvw = sample["uvw"]
    return {
        "t": row["t"],
        "car_command": row["command"],
        "quad_command": uvw,
        "setpoint": setpoints.get(int(row["t_ns"])),
        "reported_position": row["base_position"],
    }


def _joined_row(row: dict, value: float) -> dict:
    _src, wrong = _centroid_source(row)
    return {
        "t": row["t"],
        "nees": value,
        "nees_dof": 3,
        "nis": row["nis"],
        "nis_dof": row["nis_dof"],
        "pairs": len(row["pairs"]),
        "wrong_pairs": wrong,
    }


def _centroid_source(row: dict) -> tuple[list[int], int]:
    measured = row["measured_px"]
    src = list(row["led_ids"])
    width = 0 if measured is None else len(measured)
    while len(src) < width:
        src.append(-1)
    predicted = row["predicted_led"]
    wrong = 0
    for index, blob in row["pairs"]:
        if predicted is None or blob >= len(src):
            continue
        led_id = src[blob]
        paired = int(predicted[index])
        if led_id >= 0 and led_id != paired:
            wrong += 1
        elif led_id < 0:
            src[blob] = paired
    return src, wrong


def _manifest(
    root: Path, folder: Folder, kept: list, labels: list[dict], nees: list[float]
) -> None:
    rows = [row for row, _value in kept]
    nis = np.array([math.nan if row["nis"] is None else row["nis"] for row in rows], float)
    dof = np.array([row["nis_dof"] for row in rows], float)
    nees_arr = np.asarray(nees, float).reshape(1, -1)
    summary = {
        "nees": consistency.summarize(nees_arr, np.full_like(nees_arr, 3.0)),
        "nis": consistency.summarize(nis.reshape(1, -1), dof.reshape(1, -1)),
        "runs": 1,
    }
    (root / "consistency.json").write_text(json.dumps(_plain(summary)))
    gaps = np.diff([row["t"] for row in rows])
    height = float(np.median([row["quad_position"][2] for row in labels]))
    geometry = folder.record["geometry"]
    (root / "run.json").write_text(json.dumps(_run_json(folder, gaps, height, geometry)))


def _run_json(folder: Folder, gaps: object, height: float, geometry: object) -> dict:
    detail = "Gazebo iris, map velocity command" if folder.record["cmd"] else "Gazebo iris"
    return {
        "run_id": folder.bag.stem,
        "source": "bag",
        "profile": folder.bag.stem,
        "verdict_policy": "unscored",
        "control_intervals": [
            {"vehicle": "car", "detail": "recorded RC command"},
            {"vehicle": "quad", "detail": detail},
        ],
        "config": {"dt": float(np.median(gaps)) if gaps.size else 0.05, "quad_height_m": height},
        "camera_px": {
            "w": int(geometry.width),
            "h": int(geometry.height),
            "f": float(geometry.f_px),
            "cx": float(geometry.cx),
            "cy": float(geometry.cy),
        },
        "replay_labels": {
            "model": "recorded bag, example_parameters",
            "quad": "Gazebo quad, recorded velocity, viewing setpoint",
            "pair": "differ from the detector",
            "pairs": "pairs that differ from the detector",
        },
    }


def _jsonl(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(json.dumps(_plain(row)) + "\n" for row in rows))


def _plain(value: object) -> object:
    """JSON values. Non-finite numbers become null so the replay page can skip them."""
    if isinstance(value, dict):
        return {key: _plain(item) for key, item in value.items()}
    if isinstance(value, np.ndarray):
        return _plain(value.tolist())
    if isinstance(value, (list, tuple)):
        return [_plain(item) for item in value]
    if isinstance(value, (np.floating, float)):
        number = float(value)
        return None if not math.isfinite(number) else number
    if isinstance(value, (np.integer, int)) and not isinstance(value, bool):
        return int(value)
    return value
