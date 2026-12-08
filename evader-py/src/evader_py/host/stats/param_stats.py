#!/usr/bin/env python
"""Pool companion ``/companion/run_stats`` across closed bags → parameter datafiles.

Host-side only (analysis service). Writes under ``--out``:

  distributions.json  runs.csv  parameters.json  sources.json  [analysis.h5]

Uses ``evader_py.host.analyze.companion_bag_reader`` to decode bags and ``evader_py.estimation.run_stats`` only for
legacy ``--from-raw``. Inventory metadata: ``param_inventory.json`` beside this file.
"""

from __future__ import annotations

import argparse
import csv
import json
import logging
import math
import sys
from datetime import UTC, datetime
from pathlib import Path

import numpy as np

from evader_py.host.truth_keys import is_truth_row, normalize_truth_row

_HERE = Path(__file__).resolve().parent
_ROOT = _HERE.parents[4]  # …/src/evader_py/host/stats → repo root
_DEFAULT_INVENTORY = _HERE / "param_inventory.json"
_DEFAULT_OUT = _ROOT / "sim" / "results" / "analysis" / "param_stats" / "latest"

log = logging.getLogger(__name__)


def main(argv: list[str] | None = None) -> int:
    """Pool run_stats across bags into the param_stats out directory."""
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    args = _parse(argv)
    from evader_py.estimation.run_stats import ENABLED_IDS, RunStatsAccumulator, quat_to_rpy
    from evader_py.host.analyze.companion_bag_reader import open_record, session_stamp

    bags = _bags(args)
    if not bags:
        log.error("param_stats: no bags matched")
        return 2

    inventory = json.loads(Path(args.inventory).read_text())
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(UTC).strftime("%Y%m%dT%H%M%SZ")
    command = "python -m evader_py.host.stats.param_stats " + " ".join(
        argv if argv is not None else sys.argv[1:]
    )

    rows: list[dict] = []
    inputs: list[dict] = []
    errors: list[str] = []

    for bag in bags:
        meta = {
            "bag": str(bag),
            "size": bag.stat().st_size,
            "mtime": datetime.fromtimestamp(bag.stat().st_mtime, UTC).isoformat(),
            "companion_summary": "no",
            "truth": None,
        }
        try:
            data = open_record(bag)
            summaries = data.get("run_stats") or []
            if summaries:
                meta["companion_summary"] = "yes"
                estimands, notes = _from_summary(summaries[-1], ENABLED_IDS)
                origin = "companion"
            elif args.from_raw:
                truth_path = _truth_path(bag, args.truth)
                truth_rows = _read_truth(truth_path) if truth_path else (data.get("truth") or None)
                if truth_path:
                    meta["truth"] = str(truth_path)
                estimands, notes = _from_raw(data, truth_rows, RunStatsAccumulator, quat_to_rpy)
                origin = "from-raw"
            else:
                estimands = dict.fromkeys(ENABLED_IDS, float("nan"))
                notes = dict.fromkeys(
                    ENABLED_IDS, "unavailable: no /companion/run_stats (use --from-raw)"
                )
                origin = "missing"
            row = {
                "bag_id": session_stamp(bag.stem) or bag.stem,
                "bag_path": str(bag.resolve()),
                "origin": origin,
                "estimands": estimands,
                "notes": notes,
            }
            rows.append(row)
            inputs.append(meta)
        except Exception as exc:
            errors.append(f"{bag}: {exc}")
            meta["companion_summary"] = "error"
            inputs.append(meta)
            rows.append(
                {
                    "bag_id": session_stamp(bag.stem) or bag.stem,
                    "bag_path": str(bag.resolve()),
                    "origin": "error",
                    "estimands": dict.fromkeys(ENABLED_IDS, float("nan")),
                    "notes": dict.fromkeys(ENABLED_IDS, str(exc)),
                }
            )

    distributions = _pool(rows, inventory)
    parameters = _parameters(inventory, distributions)
    sources = {
        "command": command,
        "tool_stamp": f"evader_py.host.stats.param_stats · {stamp}",
        "inputs": inputs,
        "streams": inventory.get("streams") or ["/companion/run_stats"],
        "from_raw": bool(args.from_raw),
        "inventory": str(Path(args.inventory).resolve()),
        "pool_dir": str(out.resolve()),
        "replay_html": [
            str(_ROOT / "sim" / "results" / "analysis" / Path(r["bag_path"]).stem / "replay.html")
            for r in rows
        ],
    }

    _write_runs_csv(out / "runs.csv", rows, ENABLED_IDS)
    (out / "distributions.json").write_text(json.dumps(distributions, indent=2) + "\n")
    (out / "parameters.json").write_text(json.dumps(parameters, indent=2) + "\n")
    (out / "sources.json").write_text(json.dumps(sources, indent=2) + "\n")
    if _write_h5(out / "analysis.h5", parameters, distributions, rows, sources):
        log.info("param_stats: wrote %s", out / "analysis.h5")
    else:
        log.error("param_stats: skipped analysis.h5 (h5py not installed)")

    if list(out.glob("*.html")):
        log.error("param_stats: refusing HTML artifacts")
        return 3

    log.info("param_stats: wrote %s", out)
    log.info("  runs=%d errors=%d", len(rows), len(errors))
    for err in errors:
        log.error("  error: %s", err)
    return 1 if errors else 0


def _from_summary(summary: dict, ids: tuple[str, ...]) -> tuple[dict[str, float], dict[str, str]]:
    estimands = dict.fromkeys(ids, float("nan"))
    notes = dict.fromkeys(ids, "unavailable: missing from companion summary")
    names = summary.get("name") or []
    values = summary.get("value") or []
    statuses = summary.get("status") or []
    sources = summary.get("source") or []
    for i, name in enumerate(names):
        if name not in estimands:
            continue
        try:
            estimands[name] = float(values[i])
        except (TypeError, ValueError, IndexError):
            estimands[name] = float("nan")
        status = statuses[i] if i < len(statuses) else ""
        source = sources[i] if i < len(sources) else ""
        notes[name] = "; ".join(p for p in (status, source) if p) or "companion"
    return estimands, notes


def _from_raw(
    data: dict, truth_rows: list[dict] | None, Acc: type, quat_to_rpy: object
) -> tuple[dict, dict]:
    """Rebuild estimands from raw bag streams when companion summaries are absent."""
    acc = Acc()
    gate = 5.0
    for row in reversed(data.get("params") or []):
        if row.get("name") == "gate_px":
            try:
                gate = float(row["value"])
                acc.set_gate_px(gate, source="bag params")
                break
            except (TypeError, ValueError):
                pass
    else:
        acc.set_gate_px(gate, source="tree default 5")
    for row in data.get("obs") or []:
        acc.on_observation(
            float(row["t_ns"]) * 1e-9, row.get("centroids") or [], bool(row.get("pose_valid"))
        )
    for row in data.get("track") or []:
        acc.on_track_status(int(row["state"]))
    if truth_rows:
        for row in truth_rows:
            quad = row["quad"]
            yaw = math.pi / 2.0 - float(quad["yaw_ned"])
            acc.on_attitude(float(quad["roll_enu"]), float(quad["pitch_enu"]), yaw)
            acc.on_height_m(-float(quad["d"]))
    else:
        for row in data.get("tf") or []:
            qx, qy, qz, qw = row["quat"]
            roll, pitch, yaw = quat_to_rpy(qx, qy, qz, qw)
            acc.on_attitude(roll, pitch, yaw)
            acc.on_height_m(float(row["xyz"][2]))
    estimands, notes = acc.snapshot()
    for eid, note in list(notes.items()):
        notes[eid] = f"legacy --from-raw; {note}"
    return estimands, notes


def _pool(rows: list[dict], inventory: dict) -> dict:
    enabled = {str(e["id"]): e for e in inventory.get("estimands") or [] if e.get("enabled", True)}
    out: dict[str, dict] = {}
    for eid, meta in enabled.items():
        samples = [
            float(r["estimands"][eid])
            for r in rows
            if eid in r["estimands"] and math.isfinite(float(r["estimands"][eid]))
        ]
        if not samples:
            out[eid] = {
                "n": 0,
                "mean": float("nan"),
                "std": float("nan"),
                "p50": float("nan"),
                "p95": float("nan"),
                "max": float("nan"),
                "unit": meta.get("unit"),
                "design_ref": meta.get("design_ref"),
                "status_today": meta.get("status"),
                "symbol": meta.get("symbol"),
                "samples": [],
            }
            continue
        arr = np.asarray(samples, float)
        out[eid] = {
            "n": int(arr.size),
            "mean": float(arr.mean()),
            "std": float(arr.std(ddof=0)),
            "p50": float(np.percentile(arr, 50)),
            "p95": float(np.percentile(arr, 95)),
            "max": float(arr.max()),
            "unit": meta.get("unit"),
            "design_ref": meta.get("design_ref"),
            "status_today": meta.get("status"),
            "symbol": meta.get("symbol"),
            "samples": samples,
        }
    return out


def _parameters(inventory: dict, distributions: dict) -> dict:
    out: dict[str, dict] = {}
    for row in inventory.get("estimands") or []:
        if not row.get("enabled", True):
            continue
        eid = str(row["id"])
        dist = distributions.get(eid) or {}
        out[eid] = {
            "id": eid,
            "symbol": row.get("symbol"),
            "tree_value": row.get("tree_value"),
            "status": row.get("status"),
            "unit": row.get("unit"),
            "design_ref": row.get("design_ref"),
            "streams": row.get("streams"),
            "group": row.get("group"),
            "enabled": True,
            "n": dist.get("n", 0),
            "mean": dist.get("mean"),
            "std": dist.get("std"),
            "p50": dist.get("p50"),
            "p95": dist.get("p95"),
            "max": dist.get("max"),
            "samples": dist.get("samples") or [],
        }
    return out


def _write_runs_csv(path: Path, rows: list[dict], ids: tuple[str, ...]) -> None:
    fieldnames = ["bag_id", "bag_path", "origin", *ids]
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            flat = {
                "bag_id": row["bag_id"],
                "bag_path": row["bag_path"],
                "origin": row["origin"],
            }
            for eid in ids:
                value = float(row["estimands"].get(eid, float("nan")))
                flat[eid] = "" if not math.isfinite(value) else value
            writer.writerow(flat)


def _write_h5(
    path: Path, parameters: dict, distributions: dict, rows: list[dict], sources: dict
) -> bool:
    try:
        import h5py
    except ImportError:
        return False

    def _f(value: object) -> float:
        try:
            number = float(value)  # type: ignore[arg-type]
        except (TypeError, ValueError):
            return float("nan")
        return number if math.isfinite(number) else float("nan")

    with h5py.File(path, "w") as handle:
        grp = handle.create_group("parameters")
        for eid, entry in parameters.items():
            g = grp.create_group(eid)
            for key in ("symbol", "tree_value", "status", "unit", "design_ref", "streams", "group"):
                g.attrs[key] = str(entry.get(key) or "")
            g.attrs["n"] = int(entry.get("n") or 0)
            for key in ("mean", "std", "p50", "p95", "max"):
                g.attrs[key] = _f(entry.get(key))
            g.create_dataset(
                "samples", data=np.asarray([_f(v) for v in entry.get("samples") or []], float)
            )
        handle.create_dataset("runs/json", data=np.bytes_(json.dumps(rows).encode("utf-8")))
        src = handle.create_group("sources")
        src.attrs["json"] = json.dumps(sources)
        replays = sources.get("replay_html") or []
        if replays:
            dt = h5py.string_dtype(encoding="utf-8")
            src.create_dataset("replay_html", data=np.asarray(replays, dtype=object), dtype=dt)
    return True


def _bags(args: argparse.Namespace) -> list[Path]:
    bags: list[Path] = [p.expanduser().resolve() for p in (args.bags or [])]
    if args.glob_pat:
        bags.extend(sorted(Path().glob(args.glob_pat)))
    seen: set[Path] = set()
    out: list[Path] = []
    for bag in bags:
        key = bag.resolve()
        if key in seen:
            continue
        seen.add(key)
        out.append(key)
    return out


def _truth_path(bag: Path, explicit: Path | None) -> Path | None:
    from evader_py.host.analyze.companion_bag_reader import session_stamp

    if explicit is not None:
        path = explicit.expanduser().resolve()
        if not path.is_file():
            raise FileNotFoundError(path)
        return path
    stamp = session_stamp(bag.stem)
    for candidate in (
        bag.parent / f"truth_{stamp}.jsonl",
        bag.parent / "truth.jsonl",
        bag.parent.parent / f"truth_{stamp}.jsonl",
        bag.parent.parent / "truth.jsonl",
    ):
        if candidate.is_file():
            return candidate.resolve()
    return None


def _read_truth(path: Path) -> list[dict]:
    rows: list[dict] = []
    for line in path.read_text().splitlines():
        if not line.strip():
            continue
        row = json.loads(line)
        if isinstance(row, dict) and is_truth_row(normalize_truth_row(row)):
            row.pop("kind", None)
            rows.append(row)
    if not rows:
        raise ValueError(f"{path} has no truth rows")
    return rows


def _parse(argv: list[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Pool /companion/run_stats across bags → datafiles"
    )
    parser.add_argument("bags", nargs="*", type=Path)
    parser.add_argument("--glob", dest="glob_pat")
    parser.add_argument("--from-raw", action="store_true")
    parser.add_argument("--truth", type=Path)
    parser.add_argument("--out", type=Path, default=_DEFAULT_OUT)
    parser.add_argument("--inventory", type=Path, default=_DEFAULT_INVENTORY)
    parser.add_argument("--pool", action="store_true", help="accepted; pooling always runs")
    return parser.parse_args(argv)


if __name__ == "__main__":
    raise SystemExit(main())
