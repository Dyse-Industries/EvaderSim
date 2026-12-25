"""Minimal consistent 2D/3D ENU views, painted vehicles, and mission overlays for notebooks."""

from __future__ import annotations

import io
import json
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import matplotlib as mpl
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.axes import Axes
from matplotlib.patches import Ellipse, Patch
from PIL import Image
from scipy.spatial.transform import Rotation

from evader_py.estimation.beacon_detector import body_in_map, quat_to_matrix
from evader_py.estimation.debug_views import Sample, Trail
from evader_py.estimation.defaults import SIM_LED_RADIUS_M, BoreCamera, rover_platform
from evader_py.estimation.reprojection import led_color
from evader_py.goals import enu_drive
from evader_py.perception import BeaconParams, CameraParams
from evader_py.replay.store import FLIGHT_PHASES, ReplayStore, RunMeta
from evader_py.replay.truth import load_truth
from evader_py.vehicles.rover import RoverParams

_BORE = BoreCamera()
PALETTE: dict[str, str] = {
    "ugv_truth": "#ff8000",
    "ugv_est": "#2ca02c",
    "ugv_model": "#1f77b4",
    "ugv_alt": "#6a3d9a",
    "uav": "#00acc1",
    "beacon": "#d627a0",
    "beacon_bright": "#ff00ff",
    "waypoints": "#333333",
    "reverse": "#d62728",
    "grid_3d": "#248eff",
}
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


def led_rgb(led_id: int) -> tuple[float, float, float]:
    """Normalized RGB colour for ``led_id``, matching Foxglove and ``draw_bore_semantic``."""
    b, g, r = led_color(led_id)
    return (r / 255.0, g / 255.0, b / 255.0)


def apply_style() -> None:
    """Apply consistent Matplotlib rcParams across analysis notebooks."""
    mpl.rcParams["axes.grid"] = True
    mpl.rcParams["grid.alpha"] = 0.28
    mpl.rcParams["axes.titlesize"] = 11.0
    mpl.rcParams["figure.dpi"] = 110


@dataclass(frozen=True)
class RunView:
    """Loaded HDF5 signals, optional Gazebo truth, and resolved vehicle/beacon parameters."""

    run_id: str
    h5_path: Path
    meta: RunMeta
    signals: dict[str, np.ndarray]
    truth: dict[str, np.ndarray]
    rover_params: RoverParams
    beacon: BeaconParams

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
        """Return ``CameraParams`` from ``bore_ir_camera_info`` or nominal bore defaults."""
        info = self.signals.get("bore_ir_camera_info")
        if info is not None and len(info) >= 6:
            return CameraParams(int(info[0]), int(info[1]), *map(float, info[2:6]))
        return CameraParams(_BORE.width, _BORE.height, _BORE.f_px, _BORE.f_px, _BORE.cx, _BORE.cy)

    def camera_pose(self, q_pos: np.ndarray, q_rpy: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return ``(R_wc, t_wc)`` of the bore optical frame in ENU map."""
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


def _rover_params_from_meta(meta: RunMeta) -> RoverParams | None:
    """Extract ``RoverParams`` from ``meta.models`` (preferring ``/ugv/ugv_estimator``, then ``/ugv/description``)."""
    models = meta.models or {}
    for node in ("/ugv/ugv_estimator", "/ugv/description", *models.keys()):
        entries = models.get(node)
        if not entries:
            continue
        for _stamp, payload in reversed(entries):
            if not isinstance(payload, Mapping) or "rover" not in payload:
                continue
            raw = payload["rover"]
            if isinstance(raw, str):
                raw = json.loads(raw)
            if isinstance(raw, Mapping):
                return RoverParams.from_dict(dict(raw))
    return None


def load_run(
    replay_root: str | Path = "sim/results/replay",
    *,
    runs_root: str | Path = "sim/results/runs",
    tag: str | None = None,
    index: int = -1,
    h5_path: str | Path | None = None,
) -> RunView:
    """Load one HDF5 replay run, its Gazebo truth (when present), and platform geometry."""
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
    try:
        plat = rover_platform(meta.tags.rover or tag)
    except KeyError:
        plat = rover_platform()
    rp = _rover_params_from_meta(meta)
    if rp is None:
        p = plat.parameters()
        wb = float(p.lf + p.lr)
        rp = RoverParams(
            wheelbase_m=wb, track_m=round(wb * 0.78125, 4), beacon_height_m=plat.beacon_height_m
        )
    leds = tuple((float(r[0]), float(r[1]), float(r[2])) for r in plat.led_layout_body)
    return RunView(run_id, resolved, meta, signals, truth, rp, BeaconParams(leds, SIM_LED_RADIUS_M))


def enu_axes(
    ax: Axes | None = None,
    *,
    title: str = "",
    waypoints: np.ndarray | None = None,
    terrain_xyz: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None,
    flat_pad: bool = False,
) -> Axes:
    """Configure an ENU map ``Axes`` with equal aspect, standard labels, and optional terrain."""
    if ax is None:
        _, ax = plt.subplots(figsize=(6.5, 6.0))
    if terrain_xyz is not None and float(np.ptp(terrain_xyz[2])) > 1e-6:
        cs = ax.contourf(*terrain_xyz, levels=20, cmap="terrain", alpha=0.82)
        plt.colorbar(cs, ax=ax, label="ground z (m)")
    elif flat_pad:
        ax.set_facecolor("#e6e6e6")
        ax.grid(True, color="white", lw=0.8)
    if waypoints is not None and len(waypoints):
        wp = np.asarray(waypoints, dtype=float)
        ax.plot(
            wp[:, 0], wp[:, 1], "o--", c=PALETTE["waypoints"], ms=4.5, lw=0.9, label="waypoints"
        )
    ax.set_aspect("equal")
    ax.set_xlabel("x east (m)")
    ax.set_ylabel("y north (m)")
    if title:
        ax.set_title(title)
    return ax


def _keyframes(x: np.ndarray, y: np.ndarray, t: np.ndarray | None, every_s: float) -> list[int]:
    if len(x) == 0 or every_s <= 0.0:
        return []
    out, step_n, has_t = [0], max(1, round(every_s * 15)), (t is not None and len(t) == len(x))
    for k in range(1, len(x)):
        p = out[-1]
        dt_ok = (float(t[k] - t[p]) >= every_s) if has_t else ((k - p) >= step_n)  # type: ignore[index]
        if dt_ok and float(np.hypot(x[k] - x[p], y[k] - y[p])) >= 0.30:
            out.append(k)
    return out


def rover_footprint(
    x: float, y: float, yaw: float, *, steer: float = 0.0, params: RoverParams | None = None
) -> tuple[np.ndarray, list[np.ndarray]]:
    """Return top-down chassis polygon ``(5, 2)`` and four wheel segments (front steered)."""
    p = params or RoverParams()
    sc, c, s = p.wheelbase_m / 0.32, float(np.cos(yaw)), float(np.sin(yaw))
    hl, hw, wh = 0.25 * sc, 0.11 * sc, 0.05 * sc

    def _tf(pts: Sequence[tuple[float, float]]) -> np.ndarray:
        return np.array([[x + f * c - w * s, y + f * s + w * c] for f, w in pts], dtype=float)

    body = _tf([(hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw), (hl, hw)])
    wheels = [
        _tf(
            [(fx - wh * np.cos(a), fy - wh * np.sin(a)), (fx + wh * np.cos(a), fy + wh * np.sin(a))]
        )
        for fx, a in ((p.wheelbase_m / 2, steer), (-p.wheelbase_m / 2, 0.0))
        for fy in (p.track_m / 2, -p.track_m / 2)
    ]
    return body, wheels


def paint_rovers(
    ax: Axes,
    path: np.ndarray | Sequence[np.ndarray],
    *,
    t: np.ndarray | None = None,
    steer: np.ndarray | None = None,
    params: RoverParams | None = None,
    color: str = PALETTE["ugv_model"],
    label: str = "",
    every_s: float = 1.5,
) -> Axes:
    """Plot a rover XY trajectory and paint decimated chassis, steered wheels, and heading."""
    is_2d = isinstance(path, np.ndarray) and path.ndim == 2
    seq = [path[:, j] for j in range(path.shape[1])] if is_2d else list(path)  # type: ignore[union-attr]
    x, y = np.asarray(seq[0], dtype=float), np.asarray(seq[1], dtype=float)
    if len(x) == 0:
        return ax
    if len(seq) >= 3:
        yaw = np.asarray(seq[2], dtype=float)
    else:
        yaw = np.arctan2(np.gradient(y), np.gradient(x)) if len(x) > 1 else np.zeros_like(x)
    p = params or RoverParams()
    ax.plot(x, y, color=color, lw=1.6, label=label or None)
    idx = _keyframes(x, y, t, every_s)
    for k in idx:
        st = float(steer[k]) if steer is not None and k < len(steer) else 0.0
        body, wheels = rover_footprint(float(x[k]), float(y[k]), float(yaw[k]), steer=st, params=p)
        ax.fill(body[:, 0], body[:, 1], color=color, alpha=0.32, zorder=3)
        for wl in wheels:
            ax.plot(wl[:, 0], wl[:, 1], color="#222222", lw=1.6, zorder=4)
    if idx:
        ux = 0.50 * (p.wheelbase_m / 0.32) * np.cos(yaw[idx])
        uy = 0.50 * (p.wheelbase_m / 0.32) * np.sin(yaw[idx])
        ax.quiver(
            x[idx], y[idx], ux, uy, angles="xy", scale_units="xy", scale=1, color=color, zorder=4
        )
    return ax


def paint_quads(
    ax: Axes,
    pos: np.ndarray,
    rpy: np.ndarray | None = None,
    *,
    t: np.ndarray | None = None,
    color: str = PALETTE["uav"],
    label: str = "UAV",
    every_s: float = 2.5,
) -> Axes:
    """Plot a UAV XY path and decimated quad X-frames."""
    pts = np.asarray(pos, dtype=float)
    if len(pts) == 0:
        return ax
    ax.plot(pts[:, 0], pts[:, 1], "--", color=color, lw=1.3, alpha=0.85, label=label or None)
    for k in _keyframes(pts[:, 0], pts[:, 1], t, every_s):
        yk = float(rpy[k, 2]) if rpy is not None and k < len(rpy) else 0.0
        x0, y0 = float(pts[k, 0]), float(pts[k, 1])
        for ang in (yk + np.pi / 4.0, yk + 3.0 * np.pi / 4.0):
            dx, dy = 0.24 * float(np.cos(ang)), 0.24 * float(np.sin(ang))
            ax.plot([x0 - dx, x0 + dx], [y0 - dy, y0 + dy], color=color, lw=1.5, zorder=4)
    return ax


def plot_cov_ellipses(
    ax: Axes,
    xy: np.ndarray,
    cov_xy: np.ndarray,
    *,
    step: int = 25,
    n_std: float = 2.0,
    color: str = PALETTE["ugv_est"],
    label: str = "",
) -> Axes:
    """Draw planar ``n_std`` covariance ellipses from ``(N, 2, 2)`` or ``(N, 3)`` ``[cxx, cxy, cyy]``."""
    first = True
    for k in range(0, min(len(xy), len(cov_xy)), max(1, step)):
        c = cov_xy[k]
        m = c if cov_xy.ndim == 3 else np.array([[c[0], c[1]], [c[1], c[2]]])
        vals, vecs = np.linalg.eigh(0.5 * (m + m.T))
        if float(np.max(vals)) <= 1e-9:
            continue
        wh = 2.0 * n_std * np.sqrt(np.maximum(vals[::-1], 0.0))
        ang = float(np.degrees(np.arctan2(vecs[1, 1], vecs[0, 1])))
        lbl = label if (first and label) else None
        el = Ellipse(
            (float(xy[k, 0]), float(xy[k, 1])),
            float(wh[0]),
            float(wh[1]),
            angle=ang,
            alpha=0.14,
            lw=0.9,
            label=lbl,
        )
        el.set_facecolor(color)
        el.set_edgecolor(color)
        ax.add_patch(el)
        first = False
    return ax


def overlay_mission(
    ax: Axes,
    source: RunView | Mapping[str, np.ndarray],
    *,
    kind: str = "track",
    alpha: float = 0.11,
) -> list[Patch]:
    """Shade mission-state intervals (``'track'``, ``'phase'``, or ``'drive'``), keeping ``twinx()`` free."""
    sigs = source.signals if isinstance(source, RunView) else source
    if kind == "track" and (arr := sigs.get("ugv_track")) is not None and len(arr):
        t, codes, cmap = arr[:, 0], arr[:, 1], TRACK_COLORS
    elif kind == "phase" and (arr := sigs.get("uav_flight_phase")) is not None and len(arr):
        t, codes = arr[:, 0], arr[:, 2]
        cmap = {i: (n, PHASE_COLORS.get(n, "#90a4ae")) for i, n in enumerate(FLIGHT_PHASES)}
    elif kind == "drive" and (arr := sigs.get("ugv_drive")) is not None and len(arr):
        t, codes = arr[:, 0], (arr[:, 1] > 0.5).astype(float)
        cmap = {0: ("IDLE", "#cfd8dc"), 1: ("DRIVE", "#66bb6a")}
    else:
        return []
    xlo, xhi = ax.get_xlim()
    bounded = ax.has_data() and xhi > xlo
    t0, cur, seen = float(t[0]), round(float(codes[0])), {}
    for k, nxt in [(k, round(float(codes[k]))) for k in range(1, len(t))] + [(len(t) - 1, -999)]:
        t1 = (max(float(t[-1]), xhi) if bounded else float(t[-1])) if nxt == -999 else float(t[k])
        if nxt != cur and t1 > t0:
            s0, s1 = (max(t0, xlo), min(t1, xhi)) if bounded else (t0, t1)
            if s1 > s0 and cur in cmap:
                name, col = cmap[cur]
                ax.axvspan(s0, s1, color=col, alpha=alpha, lw=0, zorder=0)
                seen.setdefault(name, Patch(facecolor=col, alpha=0.42, label=f"{kind}: {name}"))
            t0, cur = t1, nxt
    if bounded:
        ax.set_xlim(xlo, xhi)
    return list(seen.values())


def _trail_xyz(pos: np.ndarray, t: np.ndarray, t_max: float) -> np.ndarray:
    tr = Trail(min_step_m=0.05, max_points=4000)
    for k, pk in enumerate(pos[t <= t_max + 1e-6]):
        tr.add(Sample(k, float(pk[0]), float(pk[1]), float(pk[2]), 0.0, 0.0, 0.0, 1.0))
    return np.array([[s.x, s.y, s.z] for s in tr.points]) if tr.points else pos[:1].astype(float)


def _draw_uav_and_pnp_3d(ax: Any, run: RunView, t_snap: float, clouds: list[np.ndarray]) -> None:
    uav_pos = uav_rpy = None
    if run.has_truth and "quad_pos" in run.truth:
        tt = run.truth["t"]
        ut = _trail_xyz(run.truth["quad_pos"], tt, t_snap)
        kq = int(np.clip(np.searchsorted(tt, t_snap), 0, len(tt) - 1))
        uav_pos, uav_rpy = run.truth["quad_pos"][kq], run.truth["quad_rpy"][kq]
    elif (up := run.signals.get("uav_pose")) is not None and len(up):
        ut = _trail_xyz(up[:, 1:4], up[:, 0], t_snap)
        kq = int(np.clip(np.searchsorted(up[:, 0], t_snap), 0, len(up) - 1))
        uav_pos = up[kq, 1:4]
        r_col = [up[kq, 5], up[kq, 6], up[kq, 4]] if up.shape[1] >= 7 else [0.0, 0.0, up[kq, 4]]
        uav_rpy = np.array(r_col, dtype=float)
    if uav_pos is None or uav_rpy is None:
        return
    ax.plot(*ut.T, color=PALETTE["uav"], lw=1.4, label="UAV path")
    clouds.append(ut)
    r_wc, t_wc = run.camera_pose(uav_pos, uav_rpy)
    cp = run.camera_params()
    w, h = float(cp.width_px), float(cp.height_px)
    for u, v in ((0.0, 0.0), (w, 0.0), (w, h), (0.0, h)):
        ray = r_wc @ np.array([(u - cp.cx) / cp.fx, (v - cp.cy) / cp.fy, 1.0])
        if ray[2] < -1e-3 and t_wc[2] > 0.0:
            hit = t_wc + min(25.0, -float(t_wc[2] / ray[2])) * ray
            ax.plot(*np.column_stack([t_wc, hit]), ":", color=PALETTE["uav"], lw=0.8, alpha=0.55)
    if (obs := run.signals.get("beacon_obs")) is not None and len(obs):
        idx = np.flatnonzero((obs[:, 0] <= t_snap + 1e-6) & (obs[:, 1] > 0.5))
        if len(idx):
            r = obs[int(idx[-1])]
            orig, rot, leds = body_in_map(
                quat_to_matrix(*r[5:9]), r[2:5], r_wc, t_wc, run.beacon.points
            )
            ax.quiver(
                *orig, *(rot[:, 0] * 0.45), color=PALETTE["beacon_bright"], lw=2, label="Beacon PnP"
            )
            cols = [led_rgb(j) for j in range(len(leds))]
            ax.scatter(*leds.T, c=cols, edgecolors="k", linewidths=0.4, s=26)


def _scene_t_span(run: RunView) -> tuple[float, float]:
    """First and last scene time over UGV odometry, UAV pose and truth (truth end wins)."""
    sig = [
        a[:, 0]
        for k in ("ugv_odom", "uav_pose")
        if (a := run.signals.get(k)) is not None and len(a)
    ]
    starts = [float(s[0]) for s in sig] + ([float(run.truth["t"][0])] if run.has_truth else [])
    t_end = (
        float(run.truth["t"][-1])
        if run.has_truth
        else max((float(s[-1]) for s in sig), default=1.0)
    )
    return min(starts, default=0.0), t_end


def plot_scene_3d(
    run: RunView,
    *,
    t_s: float | None = None,
    terrain_fn: Callable[[np.ndarray, np.ndarray], np.ndarray] | None = None,
    ax: Any = None,
    title: str | None = None,
    bounds: tuple[np.ndarray, np.ndarray] | None = None,
) -> Any:
    """Render a true-scale Foxglove-annotated 3D snapshot (trails, LEDs, PnP arrow, 2-sigma, FOV)."""
    ax = ax or plt.figure(figsize=(9.0, 6.6)).add_subplot(111, projection="3d")
    t_snap = float(t_s) if t_s is not None else _scene_t_span(run)[1]
    clouds, r_pose = [], None
    if (od := run.signals.get("ugv_odom")) is not None and len(od):
        tr = _trail_xyz(od[:, 1:4], od[:, 0], t_snap)
        ax.plot(*tr.T, color=PALETTE["ugv_est"], lw=1.8, label="UGV estimate")
        clouds.append(tr)
        k = int(np.clip(np.searchsorted(od[:, 0], t_snap), 0, len(od) - 1))
        r_pose = (od[k, 1:4], float(od[k, 4]))
        if od.shape[1] >= 9 and max(od[k, 6], od[k, 8]) > 1e-9:
            vals, vecs = np.linalg.eigh(np.array([[od[k, 6], od[k, 7]], [od[k, 7], od[k, 8]]]))
            th = np.linspace(0.0, 2.0 * np.pi, 40)
            rad = (
                2.0 * np.sqrt(np.maximum(vals, 0.0))[:, None] * np.vstack([np.cos(th), np.sin(th)])
            )
            xy = (vecs @ rad).T + od[k, 1:3]
            ax.plot(
                xy[:, 0],
                xy[:, 1],
                np.full(40, float(od[k, 3])),
                c=PALETTE["ugv_est"],
                lw=1.1,
                label="2-sigma xy",
            )
    if run.has_truth and "rover_pos" in run.truth:
        tt = run.truth["t"]
        trt = _trail_xyz(run.truth["rover_pos"], tt, t_snap)
        ax.plot(*trt.T, color=PALETTE["ugv_truth"], lw=1.8, label="UGV truth")
        clouds.append(trt)
        kt = int(np.clip(np.searchsorted(tt, t_snap), 0, len(tt) - 1))
        off = np.array([0.0, 0.0, run.rover_params.beacon_height_m])
        r_pose = r_pose or (run.truth["rover_pos"][kt] - off, float(run.truth["rover_rpy"][kt, 2]))
    if r_pose is not None:
        rp, ry = r_pose
        bh = run.rover_params.beacon_height_m
        body2d, _ = rover_footprint(float(rp[0]), float(rp[1]), ry, params=run.rover_params)
        for z in (float(rp[2]), float(rp[2] + bh)):
            ax.plot(body2d[:, 0], body2d[:, 1], np.full(len(body2d), z), color="#222222", lw=1.1)
        leds = run.beacon.points @ Rotation.from_euler("z", ry).as_matrix().T + (
            rp + np.array([0.0, 0.0, bh])
        )
        ax.scatter(*leds.T, c=[led_rgb(j) for j in range(len(leds))], s=26)
    _draw_uav_and_pnp_3d(ax, run, t_snap, clouds)
    if bounds is not None:
        lo, hi = (np.asarray(b, dtype=float) for b in bounds)
    else:
        pts_all = np.vstack(clouds) if clouds else np.array([[-4.0, -4.0, 0.0], [4.0, 4.0, 4.0]])
        lo = np.min(pts_all, axis=0) - np.array([1.2, 1.2, 0.2])
        hi = np.max(pts_all, axis=0) + np.array([1.2, 1.2, 0.6])
    xg, yg = np.meshgrid(np.linspace(lo[0], hi[0], 30), np.linspace(lo[1], hi[1], 30))
    if terrain_fn is not None:
        ax.plot_surface(xg, yg, np.vectorize(terrain_fn)(xg, yg), cmap="terrain", alpha=0.55, lw=0)
    else:
        ax.plot_wireframe(
            xg,
            yg,
            np.zeros_like(xg),
            rstride=5,
            cstride=5,
            color=PALETTE["grid_3d"],
            alpha=0.22,
            lw=0.6,
        )
    zlo = min(float(lo[2]), -0.1)
    ax.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), zlim=(zlo, hi[2]))
    ax.set(xlabel="x east (m)", ylabel="y north (m)", zlabel="z up (m)")
    ax.set_box_aspect(
        (
            max(1.0, float(hi[0] - lo[0])),
            max(1.0, float(hi[1] - lo[1])),
            max(0.8, float(hi[2] - zlo)),
        )
    )
    ax.set_title(title or f"{run.title} @ t={t_snap:.1f}s")
    ax.legend(loc="upper right", fontsize=8)
    return ax


def scene_3d_gif(
    run: RunView,
    *,
    n_frames: int = 60,
    fps: int = 10,
    dpi: int = 90,
    terrain_fn: Callable[[np.ndarray, np.ndarray], np.ndarray] | None = None,
    elev: float | None = None,
    azim: float | None = None,
) -> bytes:
    """Render ``plot_scene_3d`` swept over the run as in-memory GIF bytes with fixed bounds and view."""
    t0, t1 = _scene_t_span(run)
    fig = plt.figure(figsize=(9.0, 6.6), dpi=dpi)
    ax = fig.add_subplot(111, projection="3d")
    plot_scene_3d(run, t_s=t1, terrain_fn=terrain_fn, ax=ax)
    (x0, x1), (y0, y1), (z0, z1) = ax.get_xlim(), ax.get_ylim(), ax.get_zlim()
    bounds = (np.array([x0, y0, z0]), np.array([x1, y1, z1]))
    view = (ax.elev if elev is None else elev, ax.azim if azim is None else azim)
    frames = []
    for t_s in np.linspace(t0, t1, n_frames):
        ax.cla()
        plot_scene_3d(run, t_s=float(t_s), terrain_fn=terrain_fn, ax=ax, bounds=bounds)
        ax.view_init(*view)
        fig.canvas.draw()
        frames.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())).convert("RGB"))
    plt.close(fig)
    buf = io.BytesIO()
    frames[0].save(
        buf,
        format="GIF",
        save_all=True,
        append_images=frames[1:],
        duration=round(1000 / fps),
        loop=0,
    )
    return buf.getvalue()
