"""Loaded HDF5 replay run view and adapters for plotting libraries."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from evader_py.estimation.description import (
    DEFAULT_ROVER_MODEL,
    bore_camera,
    model_urdf_text,
    rover_geometry_from_urdf,
)
from evader_py.goals import enu_drive
from evader_py.perception import BeaconParams, CameraParams
from evader_py.replay.store import FLIGHT_PHASES, ReplayStore, RunMeta
from evader_py.replay.truth import load_truth
from evader_py.vehicles.terrain_rover import ChassisParams

_BORE = bore_camera()

TRACK_COLORS: dict[int, tuple[str, str]] = {
    0: ("ACQ", "#f0ad4e"),
    1: ("LOCK", "#4caf50"),
    2: ("COAST", "#29b6f6"),
    3: ("LOST", "#ef5350"),
}
_PHASE_HEX = (
    "#9e9e9e",
    "#bdbdbd",
    "#ffb74d",
    "#ffd54f",
    "#4fc3f7",
    "#81c784",
    "#4caf50",
    "#ba68c8",
    "#ff8a65",
)
PHASE_COLORS: dict[str, str] = dict(zip(FLIGHT_PHASES, _PHASE_HEX, strict=False))


@dataclass(frozen=True)
class RunView:
    """Loaded HDF5 signals, optional Gazebo truth, and resolved vehicle/beacon parameters."""

    run_id: str
    h5_path: Path
    meta: RunMeta
    signals: dict[str, np.ndarray]
    truth: dict[str, np.ndarray]
    chassis: ChassisParams
    beacon: BeaconParams
    beacon_height_m: float

    @property
    def title(self) -> str:
        """Short run title with scenario case and 8-char ID."""
        case = self.meta.tags.case_name() or self.meta.name or self.run_id[:8]
        return f"{case} ({self.run_id[:8]})"

    @property
    def has_truth(self) -> bool:
        """True when Gazebo ``truth.jsonl`` samples are loaded."""
        return len(self.truth.get("t", ())) > 0

    def camera_params(self) -> CameraParams:
        """Return ``CameraParams`` from ``bore_ir_camera_info`` or nominal bore defaults.

        Expects ``signals["bore_ir_camera_info"]`` to contain at least 6 entries:
        ``[width, height, fx, fy, cx, cy]``.
        """
        info = self.signals.get("bore_ir_camera_info")
        if info is not None and len(info) >= 6:
            width, height, fx, fy, cx, cy = map(float, info[:6])
        else:
            width, height, fx, fy = _BORE.width, _BORE.height, _BORE.f_px, _BORE.f_px
            cx, cy = _BORE.cx, _BORE.cy
        return CameraParams(width_px=int(width), height_px=int(height), fx=fx, fy=fy, cx=cx, cy=cy)

    def camera_pose(self, q_pos: np.ndarray, q_rpy: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return ``(R_wc, t_wc)`` (shapes ``(3, 3)`` and ``(3,)``) of the bore optical frame in ENU.

        ``q_pos`` is ENU position (m, shape ``(3,)``); ``q_rpy`` is ``xyz`` Euler angles (rad, ``(3,)``).
        """
        r_wb = Rotation.from_euler("xyz", q_rpy).as_matrix()
        t_wc = np.asarray(q_pos, dtype=float) + r_wb @ _BORE.position_body_m
        return r_wb @ _BORE.rotation_body_from_optical, t_wc

    def waypoints_enu(self) -> np.ndarray | None:
        """Extract ``(N, 2)`` ENU waypoints from scenario ``drive_path`` goal when present."""
        for g in self.meta.tags.goals:
            traj = (
                (g.get("content") or {}).get("trajectory")
                if g.get("name") == "drive_path"
                else None
            )
            if traj:
                east, north, _, _ = enu_drive(self.meta.tags.pose, traj, float(traj[0][2]))
                return np.column_stack([east, north])
        return None

    def to_rover_dict(self, *, prefer_truth: bool = True) -> dict[str, np.ndarray]:
        """Return a plain dict of rover time-series arrays for ``evader_plotlib``.

        Returns ``{}`` when the selected source (truth ``rover_pos`` or ``ugv_odom``) is absent.
        """
        out: dict[str, np.ndarray] = {}
        if prefer_truth:
            if not (self.has_truth and "rover_pos" in self.truth):
                return out
            t = np.asarray(self.truth["t"], dtype=float)
            pos = np.asarray(self.truth["rover_pos"], dtype=float)
            out["t"] = t
            out["x"] = pos[:, 0]
            out["y"] = pos[:, 1]
            out["z"] = pos[:, 2]
            if "rover_rpy" in self.truth:
                rpy = np.asarray(self.truth["rover_rpy"], dtype=float)
                out["roll_deg"] = np.degrees(rpy[:, 0])
                out["pitch_deg"] = np.degrees(rpy[:, 1])
                out["yaw"] = rpy[:, 2]
            if "rover_vel" in self.truth:
                vel = np.asarray(self.truth["rover_vel"], dtype=float)
                out["vx"] = vel[:, 0]
                out["vy"] = vel[:, 1]
                out["speed"] = np.hypot(vel[:, 0], vel[:, 1])
        elif (od := self.signals.get("ugv_odom")) is not None and len(od):
            out["t"] = od[:, 0]
            out["x"] = od[:, 1]
            out["y"] = od[:, 2]
            out["z"] = od[:, 3]
            out["yaw"] = od[:, 4]
        return out

    def mission_spans(
        self, kind: str = "track"
    ) -> tuple[np.ndarray, np.ndarray, dict[int, tuple[str, str]]] | None:
        """Return ``(t, codes, label_color_map)`` for ``overlay_mission``, or ``None`` if absent.

        Supported ``kind`` values: ``"track"`` and ``"phase"``.
        """
        sigs = self.signals
        if kind == "track" and (arr := sigs.get("ugv_track")) is not None and len(arr):
            return arr[:, 0], arr[:, 1], TRACK_COLORS
        if kind == "phase" and (arr := sigs.get("uav_flight_phase")) is not None and len(arr):
            cmap = {i: (n, PHASE_COLORS.get(n, "#90a4ae")) for i, n in enumerate(FLIGHT_PHASES)}
            return arr[:, 0], arr[:, 2], cmap
        return None


def _recorded_model(meta: RunMeta, node: str, name: str) -> dict[str, Any] | None:
    """The last ``name`` model that ``node`` recorded, or ``None`` if it recorded none."""
    entries = meta.models.get(node)
    return entries[-1][1][name] if entries else None


def load_run(
    replay_root: str | Path = "sim/replays",
    *,
    runs_root: str | Path = "sim/runs",
    tag: str | None = None,
    index: int = -1,
    h5_path: str | Path | None = None,
) -> RunView:
    """Load one HDF5 replay run, its Gazebo truth (when present), and platform geometry.

    Performs blocking disk I/O to read the HDF5 file and optional ``truth.jsonl``.

    Raises:
        FileNotFoundError: If ``h5_path`` is ``None`` and no ``.h5`` runs match under
            ``replay_root`` (with optional ``tag``).
    """
    if h5_path is None:
        runs = ReplayStore(replay_root).list_runs(tag=tag)
        if not runs:
            raise FileNotFoundError(f"No .h5 runs under {replay_root} (tag={tag!r})")
        resolved = runs[index]
    else:
        resolved = Path(h5_path)
    run_id = resolved.resolve().stem
    signals, meta = ReplayStore.load(resolved)
    tp = Path(runs_root) / run_id / "truth.jsonl"
    truth = load_truth(tp) if tp.is_file() else {"t": np.empty(0, dtype=float)}
    beacon = _recorded_model(meta, "/uav/beacon_detector", "beacon")
    robot = meta.tags.rover or DEFAULT_ROVER_MODEL
    chassis = ChassisParams.from_robot(robot)
    _, beacon_height = rover_geometry_from_urdf(model_urdf_text(robot))
    bp = BeaconParams.model_validate(beacon) if beacon else BeaconParams.from_robot(robot)
    return RunView(run_id, resolved, meta, signals, truth, chassis, bp, beacon_height)
