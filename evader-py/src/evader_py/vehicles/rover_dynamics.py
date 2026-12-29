"""Discrete ``RoverROM`` step and batched Jacobians, including asymmetric parameters and terrain."""

from __future__ import annotations

import math

import numpy as np

from evader_py.vehicles.rover import (
    DRIVE_BLEND_STICK,
    IPITCH,
    IROLL,
    ISTEER,
    IV,
    IV_LAG,
    IX,
    IY,
    IYAW,
    MAX_TAN_STEER_RAD,
    NU,
    NX,
    STEER_BLEND_SPEED_MPS,
    STEER_BLEND_STICK,
    Rover,
    RoverParams,
    smooth_deadzone,
    wrap_pi,
)


def _scalar_drive_profile(p: RoverParams, u_v_eff: float) -> float:
    v_fwd = p.top_speed_mps
    v_rev = p.top_reverse_speed_mps
    if abs(v_fwd - v_rev) < 1e-12:
        return v_fwd * u_v_eff
    au = 0.5 * (1.0 + math.tanh(u_v_eff / DRIVE_BLEND_STICK))
    return (v_rev + au * (v_fwd - v_rev)) * u_v_eff


def _vec_drive_profile(p: RoverParams, u_v_eff: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    v_fwd = p.top_speed_mps
    v_rev = p.top_reverse_speed_mps
    if abs(v_fwd - v_rev) < 1e-12:
        return v_fwd * u_v_eff, np.full_like(u_v_eff, v_fwd)
    th = np.tanh(u_v_eff / DRIVE_BLEND_STICK)
    au = 0.5 * (1.0 + th)
    dau = 0.5 * (1.0 - th * th) / DRIVE_BLEND_STICK
    v_scale = v_rev + au * (v_fwd - v_rev)
    return v_scale * u_v_eff, v_scale + dau * (v_fwd - v_rev) * u_v_eff


def _rk4_step(rover: Rover, x: np.ndarray, u: np.ndarray, dt: float) -> np.ndarray:
    """Sub-stepped RK4 step of ``RoverROM.dynamics`` using scalar math for speed."""
    if dt <= 0.0:
        return np.asarray(x, dtype=float).copy()
    p = rover.params
    u0 = float(min(1.0, max(-1.0, u[0])))
    u1 = float(min(1.0, max(-1.0 if p.reverse else 0.0, u[1])))
    inv_tau_s, inv_tau_v, inv_l = (
        1.0 / p.steer_time_constant_s,
        1.0 / p.speed_time_constant_s,
        1.0 / p.wheelbase_m,
    )
    has_delay = p.speed_delay_s > 0.0
    inv_tau_d = (1.0 / p.speed_delay_s) if has_delay else 0.0
    a_max = p.max_accel_mps2
    s_rate_max = p.steer_rate_max_rad_s
    u0_eff, _ = smooth_deadzone(u0, p.steer_deadzone)
    u1_eff, _ = smooth_deadzone(u1, p.drivetrain.deadzone)
    au = 0.5 * (1.0 + math.tanh(u0_eff / STEER_BLEND_STICK))
    d_fwd = p.max_steer_rad * (
        p.steer_gain_fwd_right + au * (p.steer_gain_fwd_left - p.steer_gain_fwd_right)
    )
    d_rev = p.max_steer_rad * (
        p.steer_gain_rev_right + au * (p.steer_gain_rev_left - p.steer_gain_rev_right)
    )
    has_rev_steer = d_rev != d_fwd
    trim_rad = p.steering.trim_rad
    yaw_bias = p.lateral_yaw_bias_per_m
    grav = p.chassis.gravity

    px, py, pz = float(x[IX]), float(x[IY]), float(x[2])
    roll, pitch, yaw = float(x[IROLL]), float(x[IPITCH]), float(x[IYAW])
    v, steer, v_lag = float(x[IV]), float(x[ISTEER]), float(x[IV_LAG])
    cp, sp = math.cos(pitch), math.sin(pitch)
    g_sp = grav * sp

    def deriv(
        yw: float, vel: float, st: float, vl: float
    ) -> tuple[float, float, float, float, float, float, float]:
        se = max(-MAX_TAN_STEER_RAD, min(MAX_TAN_STEER_RAD, st))
        u_v_eff = vl if has_delay else u1_eff
        v_tgt = _scalar_drive_profile(p, u_v_eff)
        a_raw = (v_tgt - vel) * inv_tau_v
        a_drv = a_max * math.tanh(a_raw / a_max) if a_max > 0.0 else a_raw
        d_max = (
            (d_rev + 0.5 * (1.0 + math.tanh(vel / STEER_BLEND_SPEED_MPS)) * (d_fwd - d_rev))
            if has_rev_steer
            else d_fwd
        )
        s_raw = (trim_rad + d_max * u0_eff - st) * inv_tau_s
        s_dot = s_rate_max * math.tanh(s_raw / s_rate_max) if s_rate_max > 0.0 else s_raw
        vl_dot = (u1_eff - vl) * inv_tau_d if has_delay else 0.0
        return (
            vel * cp * math.cos(yw),
            vel * cp * math.sin(yw),
            vel * sp,
            vel * (math.tan(se) * inv_l + yaw_bias),
            a_drv - g_sp,
            s_dot,
            vl_dot,
        )

    min_tau = min(p.steer_time_constant_s, p.speed_time_constant_s)
    if has_delay:
        min_tau = min(min_tau, p.speed_delay_s)
    n_sub = max(1, math.ceil(dt / max(0.25 * min_tau, 1e-3)))
    h = dt / n_sub
    half_h, sixth_h = 0.5 * h, h / 6.0
    for _ in range(n_sub):
        k1 = deriv(yaw, v, steer, v_lag)
        k2 = deriv(
            yaw + half_h * k1[3],
            v + half_h * k1[4],
            steer + half_h * k1[5],
            v_lag + half_h * k1[6],
        )
        k3 = deriv(
            yaw + half_h * k2[3],
            v + half_h * k2[4],
            steer + half_h * k2[5],
            v_lag + half_h * k2[6],
        )
        k4 = deriv(
            yaw + h * k3[3],
            v + h * k3[4],
            steer + h * k3[5],
            v_lag + h * k3[6],
        )
        px += sixth_h * (k1[0] + 2.0 * k2[0] + 2.0 * k3[0] + k4[0])
        py += sixth_h * (k1[1] + 2.0 * k2[1] + 2.0 * k3[1] + k4[1])
        pz += sixth_h * (k1[2] + 2.0 * k2[2] + 2.0 * k3[2] + k4[2])
        yaw += sixth_h * (k1[3] + 2.0 * k2[3] + 2.0 * k3[3] + k4[3])
        v += sixth_h * (k1[4] + 2.0 * k2[4] + 2.0 * k3[4] + k4[4])
        steer += sixth_h * (k1[5] + 2.0 * k2[5] + 2.0 * k3[5] + k4[5])
        v_lag += sixth_h * (k1[6] + 2.0 * k2[6] + 2.0 * k3[6] + k4[6])

    out = np.empty(NX, dtype=float)
    out[IX], out[IY], out[2] = px, py, pz
    out[IROLL] = math.remainder(roll, math.tau)
    out[IPITCH] = math.remainder(pitch, math.tau)
    out[IYAW] = math.remainder(yaw, math.tau)
    out[IV], out[ISTEER], out[IV_LAG] = v, steer, v_lag
    if rover.surface is not None:
        out = rover.settle_on_surface(out)
    return out


def _vec_deadzone(u: np.ndarray, deadzone: float) -> tuple[np.ndarray, np.ndarray]:
    if deadzone <= 0.0:
        return u, np.ones_like(u)
    d = min(deadzone, 0.9)
    inv_norm = 1.0 / (1.0 - d * math.tanh(1.0 / d))
    th = np.tanh(u / d)
    return (u - d * th) * inv_norm, (th * th) * inv_norm


def _vec_rk4_step(rover: Rover, states: np.ndarray, controls: np.ndarray, dt: float) -> np.ndarray:
    """Vectorized single RK4 step of ``RoverROM.dynamics`` across a batch of ``(states, controls)``."""
    p = rover.params
    u0 = np.clip(controls[:, 0], -1.0, 1.0)
    u1 = np.clip(controls[:, 1], -1.0 if p.reverse else 0.0, 1.0)
    u0_eff, _ = _vec_deadzone(u0, p.steer_deadzone)
    u1_eff, _ = _vec_deadzone(u1, p.drivetrain.deadzone)
    au = 0.5 * (1.0 + np.tanh(u0_eff / STEER_BLEND_STICK))
    d_fwd = p.max_steer_rad * (
        p.steer_gain_fwd_right + au * (p.steer_gain_fwd_left - p.steer_gain_fwd_right)
    )
    d_rev = p.max_steer_rad * (
        p.steer_gain_rev_right + au * (p.steer_gain_rev_left - p.steer_gain_rev_right)
    )
    has_delay = p.speed_delay_s > 0.0
    inv_tau_s = 1.0 / p.steer_time_constant_s
    inv_tau_v = 1.0 / p.speed_time_constant_s
    inv_tau_d = (1.0 / p.speed_delay_s) if has_delay else 0.0
    inv_l = 1.0 / p.wheelbase_m
    a_max = p.max_accel_mps2
    s_rate_max = p.steer_rate_max_rad_s
    trim_rad = p.steering.trim_rad
    yaw_bias = p.lateral_yaw_bias_per_m

    cp = np.cos(states[:, IPITCH])
    sp = np.sin(states[:, IPITCH])
    g_sp = p.chassis.gravity * sp

    def deriv(
        yw: np.ndarray, vel: np.ndarray, st: np.ndarray, vl: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        se = np.clip(st, -MAX_TAN_STEER_RAD, MAX_TAN_STEER_RAD)
        u_v_eff = vl if has_delay else u1_eff
        v_tgt, _ = _vec_drive_profile(p, u_v_eff)
        a_raw = (v_tgt - vel) * inv_tau_v
        a_drv = a_max * np.tanh(a_raw / a_max) if a_max > 0.0 else a_raw
        d_max = d_rev + 0.5 * (1.0 + np.tanh(vel / STEER_BLEND_SPEED_MPS)) * (d_fwd - d_rev)
        s_raw = (trim_rad + d_max * u0_eff - st) * inv_tau_s
        s_dot = s_rate_max * np.tanh(s_raw / s_rate_max) if s_rate_max > 0.0 else s_raw
        vl_dot = (u1_eff - vl) * inv_tau_d if has_delay else np.zeros_like(vel)
        return (
            vel * cp * np.cos(yw),
            vel * cp * np.sin(yw),
            vel * sp,
            vel * (np.tan(se) * inv_l + yaw_bias),
            a_drv - g_sp,
            s_dot,
            vl_dot,
        )

    yaw = states[:, IYAW].copy()
    v = states[:, IV].copy()
    steer = states[:, ISTEER].copy()
    v_lag = states[:, IV_LAG].copy()
    half_h, sixth_h = 0.5 * dt, dt / 6.0

    k1 = deriv(yaw, v, steer, v_lag)
    k2 = deriv(
        yaw + half_h * k1[3],
        v + half_h * k1[4],
        steer + half_h * k1[5],
        v_lag + half_h * k1[6],
    )
    k3 = deriv(
        yaw + half_h * k2[3],
        v + half_h * k2[4],
        steer + half_h * k2[5],
        v_lag + half_h * k2[6],
    )
    k4 = deriv(
        yaw + dt * k3[3],
        v + dt * k3[4],
        steer + dt * k3[5],
        v_lag + dt * k3[6],
    )

    out = states.copy()
    out[:, IX] += sixth_h * (k1[0] + 2.0 * k2[0] + 2.0 * k3[0] + k4[0])
    out[:, IY] += sixth_h * (k1[1] + 2.0 * k2[1] + 2.0 * k3[1] + k4[1])
    out[:, 2] += sixth_h * (k1[2] + 2.0 * k2[2] + 2.0 * k3[2] + k4[2])
    out[:, IROLL] = wrap_pi(out[:, IROLL])
    out[:, IPITCH] = wrap_pi(out[:, IPITCH])
    out[:, IYAW] = wrap_pi(yaw + sixth_h * (k1[3] + 2.0 * k2[3] + 2.0 * k3[3] + k4[3]))
    out[:, IV] = v + sixth_h * (k1[4] + 2.0 * k2[4] + 2.0 * k3[4] + k4[4])
    out[:, ISTEER] = steer + sixth_h * (k1[5] + 2.0 * k2[5] + 2.0 * k3[5] + k4[5])
    out[:, IV_LAG] = v_lag + sixth_h * (k1[6] + 2.0 * k2[6] + 2.0 * k3[6] + k4[6])
    return out


def _vec_sat_slope(raw: np.ndarray, limit: float) -> np.ndarray:
    if limit <= 0.0:
        return np.ones_like(raw)
    th = np.tanh(raw / limit)
    return 1.0 - th * th


def _vec_steer_gain(
    p: RoverParams, v: np.ndarray, u0_eff: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    g_fl, g_fr = p.steer_gain_fwd_left, p.steer_gain_fwd_right
    g_rl, g_rr = p.steer_gain_rev_left, p.steer_gain_rev_right
    if g_fl == g_fr == g_rl == g_rr:
        d_max = np.full_like(v, p.max_steer_rad * g_fl)
        return d_max, np.zeros_like(v), d_max
    th_v = np.tanh(v / STEER_BLEND_SPEED_MPS)
    th_u = np.tanh(u0_eff / STEER_BLEND_STICK)
    av = 0.5 * (1.0 + th_v)
    au = 0.5 * (1.0 + th_u)
    dav_dv = 0.5 * (1.0 - th_v * th_v) / STEER_BLEND_SPEED_MPS
    dau_du = 0.5 * (1.0 - th_u * th_u) / STEER_BLEND_STICK
    g_fwd = g_fr + au * (g_fl - g_fr)
    g_rev = g_rr + au * (g_rl - g_rr)
    g_steer = g_rev + av * (g_fwd - g_rev)
    dg_dv = dav_dv * (g_fwd - g_rev)
    dg_du = dau_du * (av * (g_fl - g_fr) + (1.0 - av) * (g_rl - g_rr))
    return (
        p.max_steer_rad * g_steer,
        p.max_steer_rad * dg_dv,
        p.max_steer_rad * (g_steer + dg_du * u0_eff),
    )


def _augmented_expm(
    rover: Rover, states: np.ndarray, controls: np.ndarray, dt: float
) -> np.ndarray:
    """Batched augmented matrix exponential ``expm(dt * [A, B; 0, 0])`` with dynamic squaring."""
    p = rover.params
    n = len(controls)
    pitch, yaw, v = states[:, IPITCH], states[:, IYAW], states[:, IV]
    steer_raw, v_lag = states[:, ISTEER], states[:, IV_LAG]
    steer = np.clip(steer_raw, -MAX_TAN_STEER_RAD, MAX_TAN_STEER_RAD)
    u0 = np.clip(controls[:, 0], -1.0, 1.0)
    u1 = np.clip(controls[:, 1], -1.0 if p.reverse else 0.0, 1.0)

    cp, sp, cy, sy, cs = np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw), np.cos(steer)
    u0_eff, d_dz_st = _vec_deadzone(u0, p.steer_deadzone)
    u1_eff, d_dz_th = _vec_deadzone(u1, p.drivetrain.deadzone)
    u_v_eff = v_lag if p.speed_delay_s > 0.0 else u1_eff
    v_tgt, dv_tgt_du = _vec_drive_profile(p, u_v_eff)
    s_a = _vec_sat_slope((v_tgt - v) / p.speed_time_constant_s, p.max_accel_mps2)
    d_max, dd_dv, dd_du_term = _vec_steer_gain(p, v, u0_eff)
    s_d = _vec_sat_slope(
        (p.steering.trim_rad + d_max * u0_eff - steer_raw) / p.steer_time_constant_s,
        p.steer_rate_max_rad_s,
    )

    aug = np.zeros((n, NX + NU, NX + NU), dtype=float)
    aug[:, IX, IPITCH] = -v * sp * cy
    aug[:, IX, IYAW] = -v * cp * sy
    aug[:, IX, IV] = cp * cy
    aug[:, IY, IPITCH] = -v * sp * sy
    aug[:, IY, IYAW] = v * cp * cy
    aug[:, IY, IV] = cp * sy
    aug[:, 2, IPITCH] = v * cp
    aug[:, 2, IV] = sp
    aug[:, IYAW, IV] = np.tan(steer) / p.wheelbase_m + p.lateral_yaw_bias_per_m
    aug[:, IYAW, ISTEER] = v / (p.wheelbase_m * cs * cs)
    aug[:, IV, IPITCH] = -p.chassis.gravity * cp
    aug[:, IV, IV] = -s_a / p.speed_time_constant_s
    aug[:, ISTEER, IV] = (s_d * dd_dv * u0_eff) / p.steer_time_constant_s
    aug[:, ISTEER, ISTEER] = -s_d / p.steer_time_constant_s
    aug[:, ISTEER, NX] = (s_d * dd_du_term / p.steer_time_constant_s) * d_dz_st
    if p.speed_delay_s > 0.0:
        aug[:, IV, IV_LAG] = s_a * dv_tgt_du / p.speed_time_constant_s
        aug[:, IV_LAG, IV_LAG] = -1.0 / p.speed_delay_s
        aug[:, IV_LAG, NX + 1] = d_dz_th / p.speed_delay_s
    else:
        aug[:, IV, NX + 1] = (s_a * dv_tgt_du / p.speed_time_constant_s) * d_dz_th

    min_tau = min(p.steer_time_constant_s, p.speed_time_constant_s)
    if p.speed_delay_s > 0.0:
        min_tau = min(min_tau, p.speed_delay_s)
    n_sq = max(2, math.ceil(math.log2(max(1.0, dt / max(0.25 * min_tau, 1e-3)))))
    h = dt / float(1 << n_sq)
    ha = aug * h
    ha2 = ha @ ha
    eye = np.eye(NX + NU, dtype=float)
    em = eye + ha + 0.5 * ha2 + (1.0 / 6.0) * (ha2 @ ha)
    for _ in range(n_sq):
        em = em @ em
    return em


def _batch_linearize(
    rover: Rover, xs: np.ndarray, us: np.ndarray, dt: float
) -> tuple[np.ndarray, np.ndarray]:
    """Vectorized midpoint-chained discrete Jacobians ``(F, G)`` resolving fast actuator dynamics."""
    n = len(xs) - 1
    p = rover.params
    min_tau = min(p.steer_time_constant_s, p.speed_time_constant_s)
    if p.speed_delay_s > 0.0:
        min_tau = min(min_tau, p.speed_delay_s)
    sub_cap = min(0.025, max(0.25 * min_tau, 1e-3))
    if dt <= sub_cap:
        em = _augmented_expm(rover, xs[:n], us, dt)
        return em[:, :NX, :NX], em[:, :NX, NX:]

    n_lin = max(2, math.ceil(dt / sub_cap))
    h_lin = dt / n_lin
    mid_xs = np.empty((n_lin, n, NX), dtype=float)
    cur = xs[:n].copy()
    for s in range(n_lin):
        mid_xs[s] = _vec_rk4_step(rover, cur, us, 0.5 * h_lin)
        if s + 1 < n_lin:
            cur = _vec_rk4_step(rover, cur, us, h_lin)

    flat_xs = mid_xs.reshape(n_lin * n, NX)
    flat_us = np.tile(us, (n_lin, 1))
    em_sub = _augmented_expm(rover, flat_xs, flat_us, h_lin).reshape(n_lin, n, NX + NU, NX + NU)
    em = em_sub[0]
    for s in range(1, n_lin):
        em = em_sub[s] @ em
    return em[:, :NX, :NX], em[:, :NX, NX:]
