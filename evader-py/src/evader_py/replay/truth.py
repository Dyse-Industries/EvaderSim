"""Gazebo truth.jsonl loading helper (NED -> ENU)."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np


def _enu_series(
    rows: list[dict], key: str, tt: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    pos = np.array([[r[key]["e"], r[key]["n"], -r[key]["d"]] for r in rows], dtype=float)
    rpy = np.column_stack(
        [
            np.array([r[key].get("roll_enu", 0.0) for r in rows], dtype=float),
            np.array([r[key].get("pitch_enu", 0.0) for r in rows], dtype=float),
            np.angle(
                np.exp(
                    1j * (np.pi / 2.0 - np.array([r[key]["yaw_ned"] for r in rows], dtype=float))
                )
            ),
        ]
    )
    dt = np.maximum(np.diff(tt)[:, None], 1e-4)
    vel = np.vstack([np.zeros((1, 3), dtype=float), np.diff(pos, axis=0) / dt])
    return pos, rpy, vel


def load_truth(path: str | Path) -> dict[str, np.ndarray]:
    """Load Gazebo ``truth.jsonl`` into ENU numpy arrays.

    Returns ``t`` plus ``<model>_{pos,rpy,vel}`` for every model recorded in truth.
    """
    p = Path(path)
    rows = [json.loads(line) for line in p.read_text(encoding="utf-8").splitlines() if line.strip()]
    if not rows:
        return {"t": np.empty(0, dtype=float)}
    tt = np.array([r["sim_time"] for r in rows], dtype=float)
    out: dict[str, np.ndarray] = {"t": tt}
    for key in [k for k in rows[0] if k != "sim_time" and isinstance(rows[0][k], dict)]:
        if all(key in r for r in rows):
            pos, rpy, vel = _enu_series(rows, key, tt)
            out[f"{key}_pos"] = pos
            out[f"{key}_rpy"] = rpy
            out[f"{key}_vel"] = vel
    return out
