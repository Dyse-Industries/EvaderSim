"""Minimal consistent 2D/3D ENU views, painted vehicles, and diagnostic plots for notebooks."""

from __future__ import annotations

import io
import itertools
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

import matplotlib as mpl
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.axes import Axes
from matplotlib.collections import LineCollection
from matplotlib.patches import Ellipse, Patch
from PIL import Image
from scipy.spatial.transform import Rotation

from evader_py.estimation.debug_views import Sample, Trail
from evader_py.estimation.description import DEFAULT_ROVER_MODEL
from evader_py.estimation.reprojection import led_color
from evader_py.perception.beacon_detector import body_in_map, quat_to_matrix
from evader_py.vehicles.terrain_rover import ChassisParams

if TYPE_CHECKING:
    from evader_py.replay.run_view import RunView

WHEEL_NAMES: tuple[str, str, str, str] = ("FL", "FR", "RR", "RL")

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


@dataclass(frozen=True)
class MissionSpan:
    """Time-stamped integer state codes and label/color mapping for ``overlay_mission``."""

    t: np.ndarray
    codes: np.ndarray
    cmap: Mapping[int, tuple[str, str]]
    kind: str = "state"


@dataclass(frozen=True)
class RoverTrace:
    """Lightweight container of rover time-series arrays (no replay dependency)."""

    t: np.ndarray
    x: np.ndarray
    y: np.ndarray
    vx: np.ndarray | None = None
    vy: np.ndarray | None = None
    yaw: np.ndarray | None = None
    speed: np.ndarray | None = None
    roll_deg: np.ndarray | None = None
    pitch_deg: np.ndarray | None = None
    lat_g: np.ndarray | None = None
    long_g: np.ndarray | None = None
    throttle_stick: np.ndarray | None = None
    steer_stick: np.ndarray | None = None
    steer_rad: np.ndarray | None = None
    fz: np.ndarray | None = None
    alpha_deg: np.ndarray | None = None
    kappa_hat: np.ndarray | None = None
    params: ChassisParams | None = None

    def as_dict(self) -> dict[str, Any]:
        """Convert populated fields into a plain dict matching dashboard keys."""
        out: dict[str, Any] = {"t": self.t, "x": self.x, "y": self.y}
        for name in (
            "vx",
            "vy",
            "yaw",
            "speed",
            "roll_deg",
            "pitch_deg",
            "lat_g",
            "long_g",
            "throttle_stick",
            "steer_stick",
            "steer_rad",
            "fz",
            "alpha_deg",
            "kappa_hat",
        ):
            val = getattr(self, name)
            if val is not None:
                out[name] = val
        return out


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


def gg_axes(
    ax: Axes | None = None,
    *,
    title: str = "g-g diagram",
    radii: Sequence[float] = (0.5, 1.0),
    show_regions: bool = True,
) -> Axes:
    """Configure an equal-aspect g-g acceleration diagram ``Axes``."""
    if ax is None:
        _, ax = plt.subplots(figsize=(5.5, 5.5))
    for r in radii:
        ax.add_patch(plt.Circle((0, 0), r, fill=False, ls=":", color="k", lw=0.8, alpha=0.45))
        if show_regions:
            ax.text(
                r * 0.707,
                r * 0.707,
                f"{r:g}g",
                fontsize=7,
                color="k",
                alpha=0.5,
                ha="left",
                va="bottom",
            )
    ax.axhline(0, color="k", lw=0.5, alpha=0.3)
    ax.axvline(0, color="k", lw=0.5, alpha=0.3)
    if show_regions and radii:
        rmax = max(radii)
        ax.text(
            0, rmax * 1.05, "accel", fontsize=7, color="k", alpha=0.45, ha="center", va="bottom"
        )
        ax.text(0, -rmax * 1.05, "brake", fontsize=7, color="k", alpha=0.45, ha="center", va="top")
        ax.text(rmax * 1.05, 0, "left", fontsize=7, color="k", alpha=0.45, ha="left", va="center")
        ax.text(
            -rmax * 1.05, 0, "right", fontsize=7, color="k", alpha=0.45, ha="right", va="center"
        )
    ax.set(title=title, xlabel="lateral (g), left +", ylabel="longitudinal (g)")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, alpha=0.3)
    return ax


def twin_legend(ax: Axes, ax2: Axes, *, fontsize: int = 8, loc: str = "best") -> None:
    """Combine legends from a primary axis and its ``twinx()`` twin."""
    (h1, l1), (h2, l2) = ax.get_legend_handles_labels(), ax2.get_legend_handles_labels()
    ax2.legend(h1 + h2, l1 + l2, fontsize=fontsize, loc=loc)
    ax2.grid(False)


def _as_dict(out: RoverTrace | Mapping[str, Any]) -> Mapping[str, Any]:
    return out.as_dict() if isinstance(out, RoverTrace) else out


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
        cs = ax.contourf(*terrain_xyz, levels=20, cmap="YlOrBr_r", alpha=0.55)
        ax.figure.colorbar(cs, ax=ax, label="ground z (m)")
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
    x: float, y: float, yaw: float, *, steer: float = 0.0, params: ChassisParams | None = None
) -> tuple[np.ndarray, list[np.ndarray]]:
    """Return top-down chassis polygon ``(5, 2)`` and four wheel segments (front steered)."""
    p = params or ChassisParams.from_robot(DEFAULT_ROVER_MODEL)
    sc, c, s = p.wheelbase / 0.32, float(np.cos(yaw)), float(np.sin(yaw))
    hl, hw, wh = 0.25 * sc, 0.11 * sc, 0.05 * sc

    def _tf(pts: Sequence[tuple[float, float]]) -> np.ndarray:
        return np.array([[x + f * c - w * s, y + f * s + w * c] for f, w in pts], dtype=float)

    body = _tf([(hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw), (hl, hw)])
    wheels = [
        _tf(
            [(fx - wh * np.cos(a), fy - wh * np.sin(a)), (fx + wh * np.cos(a), fy + wh * np.sin(a))]
        )
        for fx, a in ((p.wheelbase / 2, steer), (-p.wheelbase / 2, 0.0))
        for fy in (p.t_f / 2, -p.t_f / 2)
    ]
    return body, wheels


def paint_rovers(
    ax: Axes,
    path: np.ndarray | Sequence[np.ndarray],
    *,
    t: np.ndarray | None = None,
    steer: np.ndarray | None = None,
    params: ChassisParams | None = None,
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
    p = params or ChassisParams.from_robot(DEFAULT_ROVER_MODEL)
    ax.plot(x, y, color=color, lw=1.6, label=label or None)
    idx = _keyframes(x, y, t, every_s)
    for k in idx:
        st = float(steer[k]) if steer is not None and k < len(steer) else 0.0
        body, wheels = rover_footprint(float(x[k]), float(y[k]), float(yaw[k]), steer=st, params=p)
        ax.fill(body[:, 0], body[:, 1], color=color, alpha=0.32, zorder=3)
        for wl in wheels:
            ax.plot(wl[:, 0], wl[:, 1], color="#222222", lw=1.6, zorder=4)
    if idx:
        ux = 0.50 * (p.wheelbase / 0.32) * np.cos(yaw[idx])
        uy = 0.50 * (p.wheelbase / 0.32) * np.sin(yaw[idx])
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
    source: MissionSpan | tuple[np.ndarray, np.ndarray, Mapping[int, tuple[str, str]]] | Any,
    *,
    kind: str = "track",
    alpha: float = 0.11,
) -> list[Patch]:
    """Shade mission-state intervals from a ``MissionSpan``, ``(t, codes, cmap)``, or run view."""
    if isinstance(source, MissionSpan):
        t, codes, cmap, kind = source.t, source.codes, source.cmap, source.kind
    elif isinstance(source, tuple) and len(source) == 3:
        t, codes, cmap = source
    elif hasattr(source, "mission_spans"):
        span = source.mission_spans(kind)
        if span is None:
            return []
        t, codes, cmap = span
    else:
        sigs = source.signals if hasattr(source, "signals") else source
        if kind == "track" and (arr := sigs.get("ugv_track")) is not None and len(arr):
            t, codes, cmap = arr[:, 0], arr[:, 1], TRACK_COLORS
        else:
            return []
    if len(t) == 0:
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
        off = np.array([0.0, 0.0, run.beacon_height_m])
        r_pose = r_pose or (run.truth["rover_pos"][kt] - off, float(run.truth["rover_rpy"][kt, 2]))
    if r_pose is not None:
        rp, ry = r_pose
        bh = run.beacon_height_m
        body2d, _ = rover_footprint(float(rp[0]), float(rp[1]), ry, params=run.chassis)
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


def _overlay_spans(ax: Axes, spans: Any) -> None:
    if spans is not None:
        overlay_mission(ax, spans)


def plot_rover_dashboard(  # noqa: C901, PLR0912, PLR0915
    out: RoverTrace | Mapping[str, Any],
    *,
    title: str = "rover dashboard",
    spans: Any = None,
    terrain_xyz: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None,
    params: ChassisParams | None = None,
) -> mpl.figure.Figure:
    """Render a 3x2 diagnostic dashboard for a single rover simulation or replay trace."""
    d = _as_dict(out)
    rp = params or (out.params if isinstance(out, RoverTrace) else None)
    t = np.asarray(d["t"], dtype=float)
    x, y = np.asarray(d["x"], dtype=float), np.asarray(d["y"], dtype=float)
    fig, axs = plt.subplots(3, 2, figsize=(13, 11), layout="constrained")
    fig.suptitle(title, fontweight="bold")

    # 1. ENU path
    ax = enu_axes(axs[0, 0], title="ENU path", terrain_xyz=terrain_xyz)
    if "speed" in d and len(x) > 1:
        pts = np.column_stack([x, y]).reshape(-1, 1, 2)
        segs = np.concatenate([pts[:-1], pts[1:]], axis=1)
        speed = np.asarray(d["speed"], dtype=float)
        lc = LineCollection(segs, cmap="RdYlGn", linewidths=2.0, zorder=4)
        lc.set_array(0.5 * (speed[:-1] + speed[1:]))
        ax.add_collection(lc)
        ax.autoscale_view()
        fig.colorbar(lc, ax=ax, label="speed (m/s)")
    path = [x, y, d["yaw"]] if "yaw" in d else [x, y]
    paint_rovers(
        ax,
        path,
        t=t,
        steer=d.get("steer_rad"),
        params=rp,
        color=PALETTE["ugv_model"],
    )
    if len(x):
        ax.plot(x[0], y[0], "go", ms=7, zorder=5, label="start")

    # 2. Velocity & inputs
    ax = axs[0, 1]
    if "vx" in d:
        ax.plot(t, d["vx"], "k", lw=1.8, label="$v_x$")
    if "vy" in d:
        ax.plot(t, d["vy"], "k--", lw=1.2, alpha=0.7, label="$v_y$")
    ax.set(title="body velocity & inputs", xlabel="time (s)", ylabel="velocity (m/s)")
    _overlay_spans(ax, spans)
    if any(k in d for k in ("throttle_stick", "steer_stick", "steer_rad")):
        ax2 = ax.twinx()
        if "throttle_stick" in d:
            ax2.plot(t, d["throttle_stick"], ":", color="C2", label="throttle cmd")
        if "steer_stick" in d:
            ax2.plot(t, d["steer_stick"], "--", color="C0", alpha=0.5, label="steer cmd")
        if "steer_rad" in d:
            ax2.plot(t, d["steer_rad"], color="C1", lw=1.5, label="steer $\\delta$ (rad)")
        ax2.set(ylabel="stick / steer (rad)", ylim=(-1.1, 1.1))
        twin_legend(ax, ax2)
    else:
        ax.legend(fontsize=8)

    # 3. Attitude
    ax = axs[1, 0]
    if "roll_deg" in d:
        ax.plot(t, d["roll_deg"], label="roll")
    if "pitch_deg" in d:
        ax.plot(t, d["pitch_deg"], label="pitch")
    vals = [d[k] for k in ("roll_deg", "pitch_deg") if k in d]
    lim = max(3.0, 1.15 * float(np.abs(vals).max())) if vals else 3.0
    ax.set(title="body attitude", xlabel="time (s)", ylabel="angle (deg)", ylim=(-lim, lim))
    _overlay_spans(ax, spans)
    if vals:
        ax.legend(fontsize=8)

    # 4. g-g diagram
    ax = gg_axes(axs[1, 1], title="g-g diagram")
    if "lat_g" in d and "long_g" in d:
        sc = ax.scatter(d["lat_g"], d["long_g"], c=t, cmap="plasma", s=8)
        fig.colorbar(sc, ax=ax, label="time (s)")

    # 5. Corner normal loads
    ax = axs[2, 0]
    if "fz" in d:
        fz = np.asarray(d["fz"], dtype=float)
        for i, w in enumerate(WHEEL_NAMES):
            ax.plot(t, fz[:, i], color=f"C{i}", lw=1.4, label=f"$F_z$ {w}")
        ax.legend(fontsize=8, ncol=2)
    ax.set(title="corner normal loads $F_z$", xlabel="time (s)", ylabel="normal force (N)")
    _overlay_spans(ax, spans)

    # 6. Tire slip
    ax = axs[2, 1]
    if "alpha_deg" in d:
        alpha = np.asarray(d["alpha_deg"], dtype=float)
        for i, w in enumerate(WHEEL_NAMES):
            ax.plot(t, alpha[:, i], color=f"C{i}", lw=1.3, label=f"$\\hat\\alpha$ {w} (deg)")
    ax.set(title="relaxed tire slip", xlabel="time (s)", ylabel="slip angle $\\hat\\alpha$ (deg)")
    _overlay_spans(ax, spans)
    if "kappa_hat" in d:
        ax2 = ax.twinx()
        kappa = np.asarray(d["kappa_hat"], dtype=float)
        ax2.plot(t, kappa.mean(axis=1), "k--", lw=1.3, label="mean $\\hat\\kappa$")
        ax2.set_ylabel("longitudinal slip $\\hat\\kappa$ (-)")
        twin_legend(ax, ax2)
    elif "alpha_deg" in d:
        ax.legend(fontsize=8, ncol=2)

    return fig


def plot_model_comparison(
    results: Mapping[str, RoverTrace | Mapping[str, Any]],
    *,
    title: str = "model comparison",
    terrain_xyz: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None,
) -> mpl.figure.Figure:
    """Compare multiple rover runs in a 2x2 summary (paths, g-g envelope, peak bars)."""
    names = list(results)
    outs = [_as_dict(v) for v in results.values()]
    colors = [PALETTE["ugv_model"], PALETTE["ugv_est"], PALETTE["ugv_truth"], PALETTE["ugv_alt"]]
    fig, axs = plt.subplots(2, 2, figsize=(13, 9), layout="constrained")
    fig.suptitle(title, fontweight="bold")

    ax_map = enu_axes(axs[0, 0], title="paths", terrain_xyz=terrain_xyz)
    ax_gg = gg_axes(axs[0, 1], title="g-g envelope")
    for i, (name, out) in enumerate(zip(names, outs, strict=True)):
        c = colors[i] if i < len(colors) else f"C{i}"
        path = [out["x"], out["y"], out["yaw"]] if "yaw" in out else [out["x"], out["y"]]
        paint_rovers(
            ax_map,
            path,
            t=out.get("t"),
            steer=out.get("steer_rad"),
            color=c,
            label=name,
        )
        if "lat_g" in out and "long_g" in out:
            ax_gg.scatter(out["lat_g"], out["long_g"], color=c, s=6, alpha=0.5)
    ax_map.legend(fontsize=8)

    def _peak_bars(ax: Axes, values: Sequence[float], label: str, side: int, color: str) -> None:
        ax.bar(np.arange(len(names)) + 0.175 * side, values, 0.35, color=color, label=label)
        ax.set_xticks(range(len(names)), names, rotation=25, ha="right", fontsize=8)

    ax = axs[1, 0]
    rolls = [float(np.abs(o["roll_deg"]).max()) if "roll_deg" in o else 0.0 for o in outs]
    pitches = [float(np.abs(o["pitch_deg"]).max()) if "pitch_deg" in o else 0.0 for o in outs]
    _peak_bars(ax, rolls, "roll", -1, "C0")
    _peak_bars(ax, pitches, "pitch", 1, "C1")
    ax.set(title="peak body angles", ylabel="angle (deg)", ylim=(0, max(3.0, ax.get_ylim()[1])))
    ax.grid(True, axis="y", alpha=0.3)
    ax.legend(fontsize=8)

    ax, ax2 = axs[1, 1], axs[1, 1].twinx()
    speeds = [float(np.abs(o["speed"]).max()) if "speed" in o else 0.0 for o in outs]
    lats = [float(np.abs(o["lat_g"]).max()) if "lat_g" in o else 0.0 for o in outs]
    _peak_bars(ax, speeds, "peak speed (left)", -1, "C0")
    _peak_bars(ax2, lats, "peak |lat g| (right)", 1, "C3")
    ax.set(title="peak speed & lateral acceleration", ylabel="speed (m/s)")
    ax.grid(True, axis="y", alpha=0.3)
    ax2.set_ylabel("lateral (g)")
    twin_legend(ax, ax2)
    return fig


def plot_state_overlay(
    runs: Mapping[str, RoverTrace | Mapping[str, Any]],
    keys: Sequence[str],
    *,
    sharex: bool = True,
    spans: Any = None,
    title: str = "",
) -> mpl.figure.Figure:
    """Stacked time-series overlay of selected state keys across multiple runs."""
    n = max(1, len(keys))
    fig, axs = plt.subplots(n, 1, figsize=(11, 2.6 * n), sharex=sharex, layout="constrained")
    ax_list = np.atleast_1d(axs)
    colors = [PALETTE["ugv_model"], PALETTE["ugv_est"], PALETTE["ugv_truth"], PALETTE["ugv_alt"]]
    if title:
        fig.suptitle(title, fontweight="bold")
    for ax, key in zip(ax_list, keys, strict=True):
        for i, (name, raw) in enumerate(runs.items()):
            d = _as_dict(raw)
            if key not in d:
                continue
            c = colors[i] if i < len(colors) else f"C{i}"
            ax.plot(d["t"], d[key], color=c, lw=1.4, label=name)
        ax.set_ylabel(key)
        _overlay_spans(ax, spans)
        ax.legend(fontsize=8, loc="best")
    ax_list[-1].set_xlabel("time (s)")
    return fig


def plot_fit_residuals(
    t: np.ndarray,
    y_true: np.ndarray,
    y_pred: np.ndarray,
    *,
    labels: Sequence[str] | None = None,
    title: str = "fit residuals",
) -> mpl.figure.Figure:
    """Plot measured vs predicted traces (left) and residuals with summary stats (right)."""
    yt = np.atleast_2d(np.asarray(y_true, dtype=float).T).T
    yp = np.atleast_2d(np.asarray(y_pred, dtype=float).T).T
    if yt.ndim == 1:
        yt, yp = yt[:, None], yp[:, None]
    n_sig = yt.shape[1]
    names = list(labels) if labels is not None else [f"y[{i}]" for i in range(n_sig)]
    fig, axs = plt.subplots(n_sig, 2, figsize=(12, 2.8 * n_sig), sharex=True, layout="constrained")
    axs_2d = np.atleast_2d(axs)
    fig.suptitle(title, fontweight="bold")
    for i in range(n_sig):
        err = yp[:, i] - yt[:, i]
        rmse = float(np.sqrt(np.mean(err**2)))
        bias = float(np.mean(err))
        max_abs = float(np.max(np.abs(err)))
        ax_l, ax_r = axs_2d[i, 0], axs_2d[i, 1]
        ax_l.plot(t, yt[:, i], color=PALETTE["ugv_truth"], lw=1.5, label="measured")
        ax_l.plot(t, yp[:, i], color=PALETTE["ugv_model"], lw=1.3, ls="--", label="predicted")
        ax_l.set_ylabel(names[i])
        if i == 0:
            ax_l.set_title("measured vs predicted")
            ax_l.legend(fontsize=8)
        ax_r.axhline(0.0, color="k", lw=0.7, alpha=0.5)
        ax_r.plot(t, err, color=PALETTE["reverse"], lw=1.1)
        ax_r.set_ylabel(f"err {names[i]}")
        ax_r.text(
            0.02,
            0.92,
            f"RMSE={rmse:.3g}  bias={bias:.3g}  max|e|={max_abs:.3g}",
            transform=ax_r.transAxes,
            fontsize=8,
            va="top",
        )
        if i == 0:
            ax_r.set_title("residual (pred - meas)")
    axs_2d[-1, 0].set_xlabel("time (s)")
    axs_2d[-1, 1].set_xlabel("time (s)")
    return fig


def plot_parity(
    y_true: np.ndarray,
    y_pred: np.ndarray,
    *,
    labels: Sequence[str] | None = None,
    color_by: np.ndarray | None = None,
    title: str = "parity plot",
) -> mpl.figure.Figure:
    """Predicted-vs-actual scatter with 1:1 reference line."""
    yt = np.asarray(y_true, dtype=float)
    yp = np.asarray(y_pred, dtype=float)
    if yt.ndim == 1:
        yt, yp = yt[:, None], yp[:, None]
    n_sig = yt.shape[1]
    names = list(labels) if labels is not None else [f"y[{i}]" for i in range(n_sig)]
    fig, axs = plt.subplots(1, n_sig, figsize=(4.5 * n_sig, 4.2), layout="constrained")
    ax_list = np.atleast_1d(axs)
    fig.suptitle(title, fontweight="bold")
    for i, ax in enumerate(ax_list):
        lo = float(min(np.min(yt[:, i]), np.min(yp[:, i])))
        hi = float(max(np.max(yt[:, i]), np.max(yp[:, i])))
        ax.plot([lo, hi], [lo, hi], "k--", lw=0.9, alpha=0.6)
        if color_by is not None:
            sc = ax.scatter(yt[:, i], yp[:, i], c=color_by, cmap="viridis", s=10, alpha=0.7)
            fig.colorbar(sc, ax=ax)
        else:
            ax.scatter(yt[:, i], yp[:, i], color=PALETTE["ugv_model"], s=10, alpha=0.6)
        ax.set(title=names[i], xlabel="measured", ylabel="predicted")
        ax.set_aspect("equal", adjustable="box")
    return fig


def plot_error_by_regime(
    err: np.ndarray,
    x_vals: np.ndarray,
    *,
    xlabel: str = "operating point",
    bins: int = 10,
    title: str = "residual vs regime",
) -> mpl.figure.Figure:
    """Scatter residual against an operating variable with binned median and IQR."""
    e = np.asarray(err, dtype=float).ravel()
    xv = np.asarray(x_vals, dtype=float).ravel()
    fig, ax = plt.subplots(figsize=(7.5, 4.2), layout="constrained")
    ax.axhline(0.0, color="k", lw=0.7, alpha=0.5)
    ax.scatter(xv, e, s=8, alpha=0.25, color=PALETTE["ugv_model"])
    edges = np.linspace(float(np.min(xv)), float(np.max(xv)), max(2, bins) + 1)
    centers, med, q25, q75 = [], [], [], []
    for lo, hi in itertools.pairwise(edges):
        mask = (xv >= lo) & (xv <= hi if hi == edges[-1] else xv < hi)
        if np.any(mask):
            centers.append(0.5 * (lo + hi))
            med.append(float(np.median(e[mask])))
            q25.append(float(np.percentile(e[mask], 25)))
            q75.append(float(np.percentile(e[mask], 75)))
    if centers:
        ax.plot(centers, med, "o-", color=PALETTE["reverse"], lw=1.6, label="median")
        ax.fill_between(centers, q25, q75, color=PALETTE["reverse"], alpha=0.18, label="IQR")
        ax.legend(fontsize=8)
    ax.set(title=title, xlabel=xlabel, ylabel="residual (pred - meas)")
    return fig


def show() -> None:
    """Display the current matplotlib figure."""
    plt.plot()
