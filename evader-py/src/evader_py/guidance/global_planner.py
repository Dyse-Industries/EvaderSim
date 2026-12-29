"""Curvature-bounded Reeds-Shepp / Dubins global planner and longitudinal speed profiler."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from evader_py.guidance.ilqr import _backward_pass, _tracking_costs
from evader_py.guidance.plan import (
    IlqrConfig,
    TrajectoryPlan,
    resolve_cruise_speed,
    validate_waypoints,
)
from evader_py.vehicles.rover import (
    ISTEER,
    IV,
    IV_LAG,
    IX,
    IY,
    IYAW,
    MAX_TAN_STEER_RAD,
    NU,
    NX,
    Rover,
    RoverParams,
    wrap_pi,
)

_STEER_HEADROOM = 0.85  # Reserve 15% steering authority for closed-loop TVLQR feedback
_THROTTLE_HEADROOM = 0.90  # Reserve 10% forward throttle authority for closed-loop feedback
_TWO_PI = 2.0 * math.pi


def _mod2pi(angle: float) -> float:
    return angle % _TWO_PI


def _polar(x: float, y: float) -> tuple[float, float]:
    return math.hypot(x, y), math.atan2(y, x)


@dataclass(frozen=True)
class _EvaderPathPrimitive:
    """One metric circular-arc or straight primitive: steer in {-1, 0, +1}, signed length."""

    steer_sign: int  # +1 left, 0 straight, -1 right
    length_m: float  # > 0 forward, < 0 reverse
    radius_m: float  # turning radius R > 0 for curved primitives

    @property
    def gear(self) -> float:
        return -1.0 if self.length_m < 0.0 else 1.0

    @property
    def arc_m(self) -> float:
        return abs(self.length_m)

    @property
    def curvature(self) -> float:
        if self.steer_sign == 0:
            return 0.0
        return float(self.steer_sign) / self.radius_m


def _advance_pose(
    x: float, y: float, yaw: float, steer_sign: int, signed_len: float, radius_m: float = 1.0
) -> tuple[float, float, float]:
    if steer_sign == 0:
        return x + signed_len * math.cos(yaw), y + signed_len * math.sin(yaw), yaw
    yaw_end = yaw + steer_sign * signed_len / radius_m
    return (
        x + steer_sign * radius_m * (math.sin(yaw_end) - math.sin(yaw)),
        y - steer_sign * radius_m * (math.cos(yaw_end) - math.cos(yaw)),
        math.remainder(yaw_end, math.tau),
    )


def _verify_unit_word(
    word: list[tuple[int, float]], tx: float, ty: float, tphi: float
) -> list[tuple[int, float]] | None:
    """Filter zero-length segments and verify exact forward kinematics to ``(tx, ty, tphi)``."""
    x, y, yaw = 0.0, 0.0, 0.0
    cleaned: list[tuple[int, float]] = []
    for s, d in word:
        if -1e-8 <= d <= 1e-8:
            continue
        cleaned.append((s, d))
        if s == 0:
            x += d * math.cos(yaw)
            y += d * math.sin(yaw)
        else:
            nyaw = yaw + s * d
            x += s * (math.sin(nyaw) - math.sin(yaw))
            y -= s * (math.cos(nyaw) - math.cos(yaw))
            yaw = nyaw
    if abs(x - tx) > 1e-5 or abs(y - ty) > 1e-5 or abs(math.remainder(yaw - tphi, math.tau)) > 1e-5:
        return None
    return cleaned


def _words_csc(
    x: float, y: float, phi: float, sin_p: float, cos_p: float, *, allow_reverse: bool
) -> list[list[tuple[int, float]]]:
    """Canonical ``LSL`` and ``LSR`` words."""
    out: list[list[tuple[int, float]]] = []
    u, t_ang = _polar(x - sin_p, y - 1.0 + cos_p)
    t = _mod2pi(t_ang)
    v = _mod2pi(phi - t)
    if t <= math.pi + 1e-6 or not allow_reverse:
        out.append([(1, t), (0, u), (1, v)])
    if allow_reverse:
        t_w = math.remainder(t_ang, math.tau)
        out.append([(1, t_w), (0, u), (1, math.remainder(phi - t_w, math.tau))])

    u1, t1 = _polar(x + sin_p, y - 1.0 - cos_p)
    if u1 * u1 >= 4.0:
        u_sr = math.sqrt(max(0.0, u1 * u1 - 4.0))
        theta = math.atan2(2.0, u_sr)
        t_sr = _mod2pi(t1 + theta)
        out.append([(1, t_sr), (0, u_sr), (-1, _mod2pi(t_sr - phi))])
        if allow_reverse:
            t_w = math.remainder(t1 + theta, math.tau)
            out.append([(1, t_w), (0, u_sr), (-1, math.remainder(t_w - phi, math.tau))])
    return out


def _words_ccc(
    x: float, y: float, phi: float, sin_p: float, cos_p: float, *, allow_reverse: bool
) -> list[list[tuple[int, float]]]:
    """Canonical 3-arc ``LRL`` words (Dubins ``CCC`` and Reeds-Shepp ``C|C|C``, ``CC|C``, ``C|CC``)."""
    a = 0.5 * (x - sin_p)
    b = 0.5 * (y - 1.0 + cos_p)
    r = math.hypot(a, b)
    if r > 2.0:
        return []
    out: list[list[tuple[int, float]]] = []
    u_mag = 2.0 * math.asin(min(1.0, 0.5 * r))
    u_roots = [u_mag, _TWO_PI - u_mag]
    if allow_reverse:
        u_roots.extend([-u_mag, u_mag - _TWO_PI])
    for u_c in u_roots:
        su, omc = math.sin(u_c), 1.0 - math.cos(u_c)
        t_base = math.atan2(a * omc + b * su, a * su - b * omc) if r > 1e-8 else 0.0
        tm, tw = _mod2pi(t_base), math.remainder(t_base, math.tau)
        t_opts = (tm, tw) if (allow_reverse and abs(tm - tw) > 1e-9) else (tm,)
        for t_c in t_opts:
            v_base = phi - t_c + u_c
            vm, vw = _mod2pi(v_base), math.remainder(v_base, math.tau)
            v_opts = (vm, vw) if (allow_reverse and abs(vm - vw) > 1e-9) else (vm,)
            for v_c in v_opts:
                if allow_reverse or (t_c >= -1e-9 and u_c >= -1e-9 and v_c >= -1e-9):
                    out.append([(1, t_c), (-1, u_c), (1, v_c)])
    return out


def _words_ccsc(
    x: float, y: float, phi: float, sin_p: float, cos_p: float
) -> list[list[tuple[int, float]]]:
    """Canonical ``C | C_{pi/2} S C`` K-turn words."""
    out: list[list[tuple[int, float]]] = []
    xi, eta = x - sin_p, y - 1.0 + cos_p
    rho2 = xi * xi + eta * eta
    if rho2 >= 8.0:
        two_d = math.sqrt(rho2 - 4.0)
        t_c = math.atan2(two_d * xi - 2.0 * eta, -2.0 * xi - two_d * eta)
        v_c = math.remainder(t_c + 0.5 * math.pi - phi, math.tau)
        if t_c >= -1e-9 and v_c >= -1e-9:
            out.append(
                [(1, max(0.0, t_c)), (-1, -0.5 * math.pi), (0, -(two_d - 2.0)), (1, -max(0.0, v_c))]
            )

    xi2, eta2 = x + sin_p, 1.0 + cos_p - y
    rho_b = math.hypot(xi2, eta2)
    if rho_b >= 2.0:
        t_b = math.atan2(xi2, eta2)
        v_b = math.remainder(phi - t_b - 0.5 * math.pi, math.tau)
        if t_b >= -1e-9 and v_b >= -1e-9:
            out.append(
                [
                    (1, max(0.0, t_b)),
                    (-1, -0.5 * math.pi),
                    (0, -(rho_b - 2.0)),
                    (-1, -max(0.0, v_b)),
                ]
            )
    return out


def _unit_paths_one_way(
    x: float, y: float, phi: float, *, allow_reverse: bool
) -> list[list[tuple[int, float]]]:
    """Evaluate base words across Reeds-Shepp symmetries and verify forward kinematics."""
    symmetries = [(x, y, phi, 1.0, 1), (x, -y, -phi, 1.0, -1)]
    if allow_reverse:
        symmetries.extend([(-x, y, -phi, -1.0, 1), (-x, -y, phi, -1.0, -1)])
    valid: list[list[tuple[int, float]]] = []
    for sx, sy, sphi, len_mul, st_mul in symmetries:
        sp, cp = math.sin(sphi), math.cos(sphi)
        words = _words_csc(sx, sy, sphi, sp, cp, allow_reverse=allow_reverse)
        words.extend(_words_ccc(sx, sy, sphi, sp, cp, allow_reverse=allow_reverse))
        if allow_reverse:
            words.extend(_words_ccsc(sx, sy, sphi, sp, cp))
        for w in words:
            checked = _verify_unit_word([(st_mul * s, len_mul * d) for s, d in w], x, y, phi)
            if checked is not None:
                valid.append(checked)
    return valid


def _unit_paths_ccsc_only(x: float, y: float, phi: float) -> list[list[tuple[int, float]]]:
    """Evaluate only ``C|CSC`` words across symmetries (used via endpoint swap for ``CSC|C``)."""
    valid: list[list[tuple[int, float]]] = []
    for sx, sy, sphi, len_mul, st_mul in (
        (x, y, phi, 1.0, 1),
        (x, -y, -phi, 1.0, -1),
        (-x, y, -phi, -1.0, 1),
        (-x, -y, phi, -1.0, -1),
    ):
        sp, cp = math.sin(sphi), math.cos(sphi)
        for w in _words_ccsc(sx, sy, sphi, sp, cp):
            checked = _verify_unit_word([(st_mul * s, len_mul * d) for s, d in w], x, y, phi)
            if checked is not None:
                valid.append(checked)
    return valid


def _prune_pareto_paths(
    candidates: list[list[_EvaderPathPrimitive]], v_cruise: float, cusp_penalty_s: float
) -> list[list[_EvaderPathPrimitive]]:
    """Keep only the minimum-cost path per ``(first_gear, last_gear)`` pair."""
    best: dict[tuple[int, int], tuple[float, list[_EvaderPathPrimitive]]] = {}
    inv_v = 1.0 / max(v_cruise, 0.1)
    for prims in candidates:
        if not prims:
            return [[]]
        cost = 0.0
        cur_g = 0.0
        has_flip = False
        min_arc = math.inf
        for p in prims:
            lm = p.length_m
            arc = -lm if lm < 0.0 else lm
            if arc < min_arc:
                min_arc = arc
            g = -1.0 if lm < 0.0 else 1.0
            if cur_g != 0.0 and g != cur_g:
                has_flip = True
                cost += cusp_penalty_s
            cur_g = g
            mult = (1.03 if g < 0.0 else 1.0) * (1.04 if p.steer_sign != 0 else 1.0)
            cost += mult * arc * inv_v
        if has_flip and min_arc < 0.08:
            continue
        sgear = -1 if prims[0].length_m < 0.0 else 1
        key = (sgear, -1 if cur_g < 0.0 else 1)
        if key not in best or cost < best[key][0]:
            best[key] = (cost, prims)
    return [entry[1] for entry in best.values()]


def _candidate_se2_paths(
    q0: tuple[float, float, float],
    q1: tuple[float, float, float],
    r_fwd: float,
    r_rev: float,
    v_cruise: float,
    cusp_penalty_s: float,
    *,
    allow_reverse: bool,
) -> list[list[_EvaderPathPrimitive]]:
    """Return Pareto-pruned feasible ``_Primitive`` sequences connecting ``q0 -> q1``."""
    dx, dy = q1[0] - q0[0], q1[1] - q0[1]
    dphi = math.remainder(q1[2] - q0[2], math.tau)
    if math.hypot(dx, dy) <= 1e-6 and abs(dphi) <= 1e-6:
        return [[]]

    c0, s0 = math.cos(q0[2]), math.sin(q0[2])
    lx, ly = c0 * dx + s0 * dy, -s0 * dx + c0 * dy

    if not allow_reverse:
        raw = [
            [_EvaderPathPrimitive(s, d * r_fwd, r_fwd) for s, d in w]
            for w in _unit_paths_one_way(lx / r_fwd, ly / r_fwd, dphi, allow_reverse=False)
        ]
        return _prune_pareto_paths(raw, v_cruise, cusp_penalty_s)

    raw = []
    r_mix = max(r_fwd, r_rev)
    # Only run separate forward/reverse Dubins passes when turning radii differ meaningfully (> 8%)
    if abs(r_fwd - r_rev) > 0.08 * r_mix:
        if r_fwd < r_mix:
            raw.extend(
                [_EvaderPathPrimitive(s, d * r_fwd, r_fwd) for s, d in w]
                for w in _unit_paths_one_way(lx / r_fwd, ly / r_fwd, dphi, allow_reverse=False)
            )
        if r_rev < r_mix:
            for w in _unit_paths_one_way(-lx / r_rev, ly / r_rev, -dphi, allow_reverse=False):
                mapped = [(s, -d) for s, d in w]
                if _verify_unit_word(mapped, lx / r_rev, ly / r_rev, dphi) is not None:
                    raw.append([_EvaderPathPrimitive(s, d * r_rev, r_rev) for s, d in mapped])

    nx, ny = lx / r_mix, ly / r_mix
    for w in _unit_paths_one_way(nx, ny, dphi, allow_reverse=True):
        raw.append([_EvaderPathPrimitive(s, d * r_mix, r_mix) for s, d in w])

    c1, s1 = math.cos(q1[2]), math.sin(q1[2])
    bx = (c1 * (-dx) + s1 * (-dy)) / r_mix
    by = (-s1 * (-dx) + c1 * (-dy)) / r_mix
    for w in _unit_paths_ccsc_only(bx, by, -dphi):
        checked = _verify_unit_word([(s, -d) for s, d in reversed(w)], nx, ny, dphi)
        if checked is not None:
            raw.append([_EvaderPathPrimitive(s, d * r_mix, r_mix) for s, d in checked])

    return _prune_pareto_paths(raw, v_cruise, cusp_penalty_s)


def _planning_radii(params: RoverParams) -> tuple[float, float]:
    """Conservative forward and reverse turning radii derived from ``RoverParams``."""
    g_fwd = min(params.steer_gain_fwd_left, params.steer_gain_fwd_right)
    g_rev = min(params.steer_gain_rev_left, params.steer_gain_rev_right)
    d_fwd = _STEER_HEADROOM * min(MAX_TAN_STEER_RAD, max(1e-3, params.max_steer_rad * g_fwd))
    d_rev = _STEER_HEADROOM * min(MAX_TAN_STEER_RAD, max(1e-3, params.max_steer_rad * g_rev))
    return params.wheelbase_m / math.tan(d_fwd), params.wheelbase_m / math.tan(d_rev)


def _intrinsic_cost(
    prims: list[_EvaderPathPrimitive], v_cruise: float, cusp_penalty_s: float
) -> tuple[float, float]:
    """Internal traversal time + internal cusp penalties of non-empty ``prims``."""
    cost = 0.0
    cur_gear: float | None = None
    for p in prims:
        g = p.gear
        if cur_gear is not None and g != cur_gear:
            cost += cusp_penalty_s
        cur_gear = g
        rev_bias = 1.03 if g < 0.0 else 1.0
        curve_bias = 1.04 if p.steer_sign != 0 else 1.0
        cost += rev_bias * curve_bias * p.arc_m / max(v_cruise, 0.1)
    assert cur_gear is not None
    return cost, cur_gear


def _transition_cost(
    prims: list[_EvaderPathPrimitive],
    prev_gear: float | None,
    v_cruise: float,
    cusp_penalty_s: float,
) -> tuple[float, float] | None:
    """Total cost of ``prims`` after arriving in ``prev_gear``."""
    if not prims:
        return 0.0, (1.0 if prev_gear is None else prev_gear)
    first_g = prims[0].gear
    if prev_gear is not None and first_g != prev_gear and prims[0].arc_m < 0.08:
        return None
    base_cost, end_g = _intrinsic_cost(prims, v_cruise, cusp_penalty_s)
    extra = 0.0
    if prev_gear is not None and first_g != prev_gear:
        extra = cusp_penalty_s
    elif prev_gear is None and first_g < 0.0:
        extra = 0.25 * cusp_penalty_s
    return base_cost + extra, end_g


def _intermediate_waypoint_arcs(
    q_start: tuple[float, float, float],
    prims: list[_EvaderPathPrimitive],
    inter_wps: Sequence[tuple[float, float]],
    corridor_m: float,
    poly_len_m: float,
) -> list[float] | None:
    """Verify ``prims`` visits ``inter_wps`` in monotonic arc order within ``corridor_m``."""
    if not inter_wps:
        return []
    total_arc = sum(p.arc_m for p in prims)
    # Triangle-inequality pre-filter: a curve much shorter than the polyline cannot visit all points
    if total_arc <= 1e-6 or total_arc + 2.0 * len(inter_wps) * corridor_m < poly_len_m:
        return None
    ds = 0.12
    s_pts = [0.0]
    x_pts = [q_start[0]]
    y_pts = [q_start[1]]
    qx, qy, qyaw = q_start
    acc = 0.0
    for p in prims:
        n_sub = max(1, math.ceil(p.arc_m / ds))
        for m in range(1, n_sub + 1):
            frac = m / n_sub
            px, py, _ = _advance_pose(qx, qy, qyaw, p.steer_sign, p.length_m * frac, p.radius_m)
            s_pts.append(acc + p.arc_m * frac)
            x_pts.append(px)
            y_pts.append(py)
        acc += p.arc_m
        qx, qy, qyaw = _advance_pose(qx, qy, qyaw, p.steer_sign, p.length_m, p.radius_m)

    corr2 = corridor_m * corridor_m
    arcs: list[float] = []
    min_idx = 0
    n_pts = len(s_pts)
    for wx, wy in inter_wps:
        best_d2 = math.inf
        best_k = min_idx
        for k in range(min_idx, n_pts):
            dx, dy = x_pts[k] - wx, y_pts[k] - wy
            d2 = dx * dx + dy * dy
            if d2 < best_d2:
                best_d2 = d2
                best_k = k
        if best_d2 > corr2:
            return None
        min_idx = best_k
        arcs.append(s_pts[best_k])
    return arcs


def _waypoint_heading_candidates(
    pts: list[tuple[float, float]],
    idx: int,
    init_yaw: float,
    *,
    allow_reverse: bool,
) -> tuple[list[float], int]:
    """Return ``(all_candidate_yaws, n_forward_yaws)`` at ``pts[idx]`` (``idx >= 1``)."""
    px, py = pts[idx - 1]
    wx, wy = pts[idx]
    in_chord = math.atan2(wy - py, wx - px) if math.hypot(wx - px, wy - py) > 1e-6 else init_yaw
    fwd_angles: list[float] = [in_chord]
    rev_seeds: list[float] = [in_chord]
    if idx + 1 < len(pts):
        nx, ny = pts[idx + 1]
        if math.hypot(nx - wx, ny - wy) > 1e-6:
            out_chord = math.atan2(ny - wy, nx - wx)
            dchi = math.remainder(out_chord - in_chord, math.tau)
            fwd_angles.append(out_chord)
            rev_seeds.append(out_chord)
            if abs(dchi) < 0.96 * math.pi:
                bis = math.remainder(in_chord + 0.5 * dchi, math.tau)
                fwd_angles.extend(
                    [
                        bis,
                        math.remainder(bis - 0.35, math.tau),
                        math.remainder(bis + 0.35, math.tau),
                    ]
                )
                rev_seeds.append(bis)
    else:
        for offset in (-0.8, -0.4, 0.4, 0.8):
            fwd_angles.append(math.remainder(in_chord + offset, math.tau))

    unique: list[float] = []
    for a in fwd_angles:
        if all(abs(math.remainder(a - u, math.tau)) > 0.05 for u in unique):
            unique.append(a)
    n_fwd = len(unique)
    if allow_reverse:
        for a in rev_seeds:
            ra = math.remainder(a + math.pi, math.tau)
            if all(abs(math.remainder(ra - u, math.tau)) > 0.05 for u in unique):
                unique.append(ra)
    return unique, n_fwd


_NodeTuple = tuple[
    float,
    float | None,
    float,
    int,
    int,
    list[_EvaderPathPrimitive],
    list[tuple[float, float, float]],
]


def _relax_span_transitions(  # noqa: PLR0913
    *,
    j: int,
    i: int,
    pts: list[tuple[float, float]],
    poly_len_m: float,
    prev_layer: list[_NodeTuple],
    cand_yaws: list[float],
    n_fwd_yaws: int,
    r_fwd: float,
    r_rev: float,
    v_cruise: float,
    cusp_s: float,
    corridor_m: float,
    allow_reverse: bool,
    best_at_node: dict[tuple[int, int], _NodeTuple],
) -> None:
    """Relax all feasible SE(2) transitions from waypoint ``j`` to waypoint ``i``."""
    is_shortcut = j < i - 1
    inter_wps = pts[j + 1 : i]
    by_pyaw: dict[float, list[tuple[int, float | None, float]]] = {}
    for p_idx, (pyaw, pgear, pcost, *_rest) in enumerate(prev_layer):
        if is_shortcut and pgear is not None and pgear < 0.0:
            continue
        by_pyaw.setdefault(pyaw, []).append((p_idx, pgear, pcost))

    active_yaws = cand_yaws[:n_fwd_yaws] if is_shortcut else cand_yaws
    for y_idx, cyaw in enumerate(active_yaws):
        q_dst = (pts[i][0], pts[i][1], cyaw)
        for pyaw, parent_group in by_pyaw.items():
            q_src = (pts[j][0], pts[j][1], pyaw)
            paths = _candidate_se2_paths(
                q_src,
                q_dst,
                r_fwd,
                r_rev,
                v_cruise,
                cusp_s,
                allow_reverse=allow_reverse and not is_shortcut,
            )
            for prims in paths:
                inter_arcs = (
                    _intermediate_waypoint_arcs(q_src, prims, inter_wps, corridor_m, poly_len_m)
                    if is_shortcut
                    else []
                )
                if inter_arcs is None:
                    continue
                total_arc = sum(p.arc_m for p in prims)
                wp_arcs = [
                    *(
                        (arc_s, iw[0], iw[1])
                        for arc_s, iw in zip(inter_arcs, inter_wps, strict=True)
                    ),
                    (total_arc, pts[i][0], pts[i][1]),
                ]
                for p_idx, pgear, pcost in parent_group:
                    tr = _transition_cost(prims, pgear, v_cruise, cusp_s)
                    if tr is None:
                        continue
                    dcost, egear = tr
                    tot = pcost + dcost
                    key = (y_idx, 1 if egear >= 0.0 else -1)
                    if key not in best_at_node or tot < best_at_node[key][2]:
                        best_at_node[key] = (cyaw, egear, tot, j, p_idx, prims, wp_arcs)


def _solve_primitive_route(
    x0: np.ndarray,
    waypoints: Sequence[tuple[float, float]],
    params: RoverParams,
    v_cruise: float,
    corridor_m: float,
) -> list[tuple[list[_EvaderPathPrimitive], list[tuple[float, float, float]]]]:
    """Select minimum-time Reeds-Shepp/Dubins route visiting all ``waypoints`` in order."""
    p0 = (float(x0[IX]), float(x0[IY]))
    yaw0, v0 = float(x0[IYAW]), float(x0[IV])
    wps = list(waypoints)
    if len(wps) > 1 and math.hypot(wps[0][0] - p0[0], wps[0][1] - p0[1]) <= 1e-2:
        wps = wps[1:]

    pts = [p0, *wps]
    r_fwd, r_rev = _planning_radii(params)
    r_max = max(r_fwd, r_rev)
    cusp_s = 2.0 * params.speed_time_constant_s
    init_gear: float | None = (1.0 if v0 >= 0.0 else -1.0) if abs(v0) > 0.1 else None
    layers: list[list[_NodeTuple]] = [[(yaw0, init_gear, 0.0, -1, -1, [], [])]]

    chord_cum = [0.0]
    for k in range(1, len(pts)):
        chord_cum.append(
            chord_cum[-1] + math.hypot(pts[k][0] - pts[k - 1][0], pts[k][1] - pts[k - 1][1])
        )

    for i in range(1, len(pts)):
        cand_yaws, n_fwd_yaws = _waypoint_heading_candidates(
            pts, i, yaw0, allow_reverse=params.reverse
        )
        best_at_node: dict[tuple[int, int], _NodeTuple] = {}

        for j in range(i - 1, max(0, i - 5) - 1, -1):
            poly_len = chord_cum[i] - chord_cum[j]
            if j < i - 1:
                direct_d = math.hypot(pts[i][0] - pts[j][0], pts[i][1] - pts[j][1])
                if poly_len > 3.2 * r_max or poly_len > direct_d + 1.5 * r_max:
                    break
            _relax_span_transitions(
                j=j,
                i=i,
                pts=pts,
                poly_len_m=poly_len,
                prev_layer=layers[j],
                cand_yaws=cand_yaws,
                n_fwd_yaws=n_fwd_yaws,
                r_fwd=r_fwd,
                r_rev=r_rev,
                v_cruise=v_cruise,
                cusp_s=cusp_s,
                corridor_m=corridor_m,
                allow_reverse=params.reverse,
                best_at_node=best_at_node,
            )

        if not best_at_node:
            pyaw, pgear, pcost, *_ = layers[i - 1][0]
            layers.append([(pyaw, pgear, pcost, i - 1, 0, [], [(0.0, pts[i][0], pts[i][1])])])
        else:
            layers.append(list(best_at_node.values()))

    route_spans: list[tuple[list[_EvaderPathPrimitive], list[tuple[float, float, float]]]] = []
    cur_layer = len(layers) - 1
    cur_idx = int(np.argmin([node[2] for node in layers[cur_layer]]))
    while cur_layer > 0:
        _yaw, _gear, _cost, parent_layer, parent_idx, prims, wp_arcs = layers[cur_layer][cur_idx]
        route_spans.append((prims, wp_arcs))
        cur_layer, cur_idx = parent_layer, parent_idx
    route_spans.reverse()
    return route_spans


def _evaluate_spatial_geometry(
    q_start: tuple[float, float, float],
    prims: list[_EvaderPathPrimitive],
    gear: float,
    s_grid: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, tuple[float, float, float]]:
    """Evaluate exact piecewise-analytic ``(x, y, yaw, kappa)`` along ``s_grid``."""
    cum_ends: list[tuple[float, _EvaderPathPrimitive, tuple[float, float, float]]] = []
    qx, qy, qyaw = q_start
    acc = 0.0
    for p in prims:
        q_origin = (qx, qy, qyaw)
        acc += p.arc_m
        cum_ends.append((acc, p, q_origin))
        qx, qy, qyaw = _advance_pose(qx, qy, qyaw, p.steer_sign, p.length_m, p.radius_m)
    q_end = (qx, qy, qyaw)

    n_pts = len(s_grid)
    xs_s = np.empty(n_pts, dtype=float)
    ys_s = np.empty(n_pts, dtype=float)
    yaws_s = np.empty(n_pts, dtype=float)
    kappas_s = np.empty(n_pts, dtype=float)

    p_idx = 0
    s_prev = 0.0
    for j, s_val in enumerate(s_grid):
        while p_idx + 1 < len(cum_ends) and s_val > cum_ends[p_idx][0] + 1e-12:
            s_prev = cum_ends[p_idx][0]
            p_idx += 1
        _s_end_p, prim, (ox, oy, oyaw) = cum_ends[p_idx]
        loc_arc = max(0.0, min(prim.arc_m, float(s_val) - s_prev))
        px, py, pyaw = _advance_pose(ox, oy, oyaw, prim.steer_sign, gear * loc_arc, prim.radius_m)
        xs_s[j], ys_s[j], yaws_s[j], kappas_s[j] = px, py, pyaw, prim.curvature
    xs_s[-1], ys_s[-1], yaws_s[-1] = q_end
    return xs_s, ys_s, yaws_s, kappas_s, q_end


def _longitudinal_speed_profile(
    n_spatial: int,
    ds: float,
    v_start_mag: float,
    v_cruise: float,
    params: RoverParams,
) -> tuple[np.ndarray, np.ndarray]:
    """Forward-backward longitudinal speed ``v_prof`` and timestamp ``t_grid`` arrays."""
    tau_v = params.speed_time_constant_s
    v_top = params.top_speed_mps
    a_max = params.max_accel_mps2

    def _cap_acc(raw_a: float) -> float:
        return a_max * math.tanh(raw_a / a_max) if a_max > 0.0 else raw_a

    v_prof = np.empty(n_spatial + 1, dtype=float)
    v_prof[0] = min(v_cruise, max(0.0, v_start_mag))
    for j in range(n_spatial):
        a_drv = max(0.08, _cap_acc((_THROTTLE_HEADROOM * v_top - v_prof[j]) / tau_v))
        v_prof[j + 1] = min(v_cruise, math.sqrt(v_prof[j] * v_prof[j] + 2.0 * a_drv * ds))

    v_prof[-1] = 0.0
    brake_stick = 0.45 if params.reverse else 0.0
    for j in range(n_spatial - 1, -1, -1):
        a_dec = max(0.10, _cap_acc((v_prof[j + 1] + brake_stick * v_top) / tau_v))
        v_bwd = math.sqrt(v_prof[j + 1] * v_prof[j + 1] + 2.0 * a_dec * ds)
        if v_bwd < v_prof[j]:
            v_prof[j] = v_bwd

    t_grid = np.zeros(n_spatial + 1, dtype=float)
    for j in range(n_spatial):
        t_grid[j + 1] = t_grid[j] + ds / max(0.08, 0.5 * (v_prof[j] + v_prof[j + 1]))
    return v_prof, t_grid


def _sample_gear_segment(
    q_start: tuple[float, float, float],
    prims: list[_EvaderPathPrimitive],
    gear: float,
    v_start_mag: float,
    v_cruise: float,
    dt: float,
    params: RoverParams,
    wp_arcs: list[tuple[float, float, float]],
) -> tuple[np.ndarray, np.ndarray, tuple[float, float, float], list[tuple[int, float, float]]]:
    """Build smooth time-indexed ``(states, controls, q_end, wp_marks)`` for one gear segment."""
    total_arc = sum(p.arc_m for p in prims)
    if total_arc <= 1e-5:
        st = np.zeros((2, NX), dtype=float)
        st[:, IX], st[:, IY], st[:, IYAW] = q_start[0], q_start[1], q_start[2]
        return st, np.zeros((1, NU), dtype=float), q_start, [(1, wx, wy) for _, wx, wy in wp_arcs]

    ds_nom = min(0.05, max(0.01, 0.25 * v_cruise * dt))
    n_spatial = max(4, math.ceil(total_arc / ds_nom))
    s_grid = np.linspace(0.0, total_arc, n_spatial + 1)
    xs_s, ys_s, yaws_s, kappas_s, q_end = _evaluate_spatial_geometry(q_start, prims, gear, s_grid)
    v_prof, t_grid = _longitudinal_speed_profile(
        n_spatial, total_arc / n_spatial, v_start_mag, v_cruise, params
    )

    total_t = float(t_grid[-1])
    n_steps = max(1, round(total_t / dt))
    s_samples = np.interp(np.linspace(0.0, total_t, n_steps + 1), t_grid, s_grid)
    s_samples[-1] = total_arc

    v_mag_t = np.interp(s_samples, s_grid, v_prof)
    v_mag_t[-1] = 0.0
    states = np.zeros((n_steps + 1, NX), dtype=float)
    states[:, IX] = np.interp(s_samples, s_grid, xs_s)
    states[:, IY] = np.interp(s_samples, s_grid, ys_s)
    states[:, IYAW] = wrap_pi(np.interp(s_samples, s_grid, np.unwrap(yaws_s)))
    states[:, IV] = gear * v_mag_t
    states[:, ISTEER] = np.arctan(params.wheelbase_m * np.interp(s_samples, s_grid, kappas_s))

    controls = np.zeros((n_steps, NU), dtype=float)
    u_v_min = -1.0 if params.reverse else 0.0
    v_top = params.top_speed_mps
    for k in range(n_steps):
        vk = float(states[k, IV])
        dv_dt = float(states[k + 1, IV] - vk) / dt
        controls[k, 1] = max(u_v_min, min(1.0, (vk + params.speed_time_constant_s * dv_dt) / v_top))

        sk = float(states[k, ISTEER])
        s_target = sk + params.steer_time_constant_s * float(states[k + 1, ISTEER] - sk) / dt
        if gear >= 0.0:
            g_st = params.steer_gain_fwd_left if s_target >= 0.0 else params.steer_gain_fwd_right
        else:
            g_st = params.steer_gain_rev_left if s_target >= 0.0 else params.steer_gain_rev_right
        controls[k, 0] = max(-1.0, min(1.0, s_target / max(1e-4, params.max_steer_rad * g_st)))
        states[k, IV_LAG] = controls[k, 1]

    marks = [(int(np.argmin(np.abs(s_samples - w_s))), wx, wy) for w_s, wx, wy in wp_arcs]
    return states, controls, q_end, marks


def _group_gear_segments(
    route_spans: list[tuple[list[_EvaderPathPrimitive], list[tuple[float, float, float]]]],
) -> list[tuple[float, list[_EvaderPathPrimitive], list[tuple[float, float, float]]]]:
    """Group consecutive primitives of equal gear sign and map waypoint arc-lengths."""
    seg_groups: list[
        tuple[float, list[_EvaderPathPrimitive], list[tuple[float, float, float]]]
    ] = []
    cur_prims: list[_EvaderPathPrimitive] = []
    cur_wps: list[tuple[float, float, float]] = []
    cur_arc = 0.0
    cur_gear: float | None = None

    for leg, span_wps in route_spans:
        if not leg:
            cur_wps.extend((cur_arc, wx, wy) for _, wx, wy in span_wps)
            continue
        span_cum = [0.0]
        for p in leg:
            span_cum.append(span_cum[-1] + p.arc_m)
        w_ptr = 0
        for p_i, p in enumerate(leg):
            g = p.gear
            if cur_gear is not None and g != cur_gear:
                seg_groups.append((cur_gear, cur_prims, cur_wps))
                cur_prims, cur_wps, cur_arc = [], [], 0.0
            cur_gear = g
            p_s0, p_s1 = span_cum[p_i], span_cum[p_i + 1]
            cur_prims.append(p)
            while w_ptr < len(span_wps) and span_wps[w_ptr][0] <= p_s1 + 1e-9:
                ws, wx, wy = span_wps[w_ptr]
                cur_wps.append((cur_arc + max(0.0, ws - p_s0), wx, wy))
                w_ptr += 1
            cur_arc += p.arc_m
        while w_ptr < len(span_wps):
            _, wx, wy = span_wps[w_ptr]
            cur_wps.append((cur_arc, wx, wy))
            w_ptr += 1

    if cur_prims or not seg_groups:
        seg_groups.append((1.0 if cur_gear is None else cur_gear, cur_prims, cur_wps))
    elif cur_wps:
        g_last, p_last, w_last = seg_groups[-1]
        seg_groups[-1] = (g_last, p_last, [*w_last, *cur_wps])
    return seg_groups


def plan_global(
    x0: np.ndarray,
    waypoints: Sequence[tuple[float, float]],
    params: RoverParams,
    config: IlqrConfig | None = None,
    *,
    speed_mps: float | None = None,
) -> TrajectoryPlan:
    """Plan a curvature-bounded global trajectory with smooth cusp stops and TVLQR feedback gains."""
    cfg = config or IlqrConfig()
    dt = float(cfg.dt)
    wps = validate_waypoints([w[0] for w in waypoints], [w[1] for w in waypoints])
    v_cruise = resolve_cruise_speed(speed_mps, params)

    route_spans = _solve_primitive_route(
        x0, wps, params, v_cruise, corridor_m=0.45 * float(cfg.arrival_radius_m)
    )
    seg_groups = _group_gear_segments(route_spans)
    rover = Rover(params)

    all_states: list[np.ndarray] = []
    all_controls: list[np.ndarray] = []
    all_gains: list[np.ndarray] = []
    segments: list[tuple[int, int, float]] = []
    marks: list[tuple[int, float, float]] = []

    q_cur = (float(x0[IX]), float(x0[IY]), float(x0[IYAW]))
    v0 = float(x0[IV])
    n_ctrl_total = 0

    for seg_i, (gear, prims, wp_arcs) in enumerate(seg_groups):
        v_start = max(0.0, gear * v0) if seg_i == 0 else 0.0
        st_seg, u_seg, q_cur, seg_marks = _sample_gear_segment(
            q_cur, prims, gear, v_start, v_cruise, dt, params, wp_arcs
        )
        if seg_i == 0:
            st_seg[0, ISTEER] = float(x0[ISTEER])

        stage_fn, term_fn = _tracking_costs(st_seg, u_seg, cfg)
        bp = _backward_pass(rover, st_seg, u_seg, dt, 1e-4, stage_fn, term_fn)
        g_seg = bp[1] if bp is not None else np.zeros((len(u_seg), NU, NX), dtype=float)

        seg_start = n_ctrl_total
        all_states.append(st_seg if seg_i == 0 else st_seg[1:])
        all_controls.append(u_seg)
        all_gains.append(g_seg)
        n_ctrl_total += len(u_seg)
        segments.append((seg_start, n_ctrl_total, gear))
        marks.extend((seg_start + local_step, wx, wy) for local_step, wx, wy in seg_marks)

    return TrajectoryPlan(
        dt=dt,
        states=np.vstack(all_states),
        controls=np.vstack(all_controls),
        gains=np.vstack(all_gains),
        params=params,
        cost=0.0,
        iterations=1,
        waypoints=tuple(marks),
        segments=tuple(segments),
    )
