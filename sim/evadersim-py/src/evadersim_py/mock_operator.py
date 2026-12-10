"""Simulated rover operator: sends MAVLink RC_CHANNELS_OVERRIDE from truth.jsonl or RC replay."""

from __future__ import annotations

import json
import math
import socket
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

from evader_py.rc_channels import CHANNEL_COUNT, PWM_UNSET, axis_to_pwm, rc_packet

SIM_RC_PORT = 5511
RC_HZ = 20.0
REACHED_M = 0.6
STOP_SPEED_MPS = 0.15
TIP_WAIT_S = 1.0
MAX_STEER = 0.8
MAX_THROTTLE = 0.65
KP_HEADING = 1.2
KP_SPEED = 0.35


def load_rc(path: Path) -> list[dict[str, float]]:
    """Load RC replay rows from a JSONL file."""
    rows: list[dict[str, float]] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.strip():
            rows.append(json.loads(line))
    return rows


def _wrap_pi(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def forward_target(pose: dict[str, float], distance_m: float) -> tuple[float, float]:
    """Target (north, east) ``distance_m`` ahead of ``pose``."""
    yaw = math.radians(float(pose.get("yaw_deg", 0.0)))
    return float(pose["n"]) + distance_m * math.cos(yaw), float(pose["e"]) + distance_m * math.sin(
        yaw
    )


def path_waypoints(
    shape: str, size_m: float, pose: dict[str, float], seed: int = 0
) -> list[tuple[float, float]]:
    """Closed-path waypoints in (north, east) around ``pose``."""
    n0, e0 = float(pose["n"]), float(pose["e"])
    yaw = math.radians(float(pose.get("yaw_deg", 0.0)))
    r = size_m / 2.0
    if shape == "rectangle":
        local = [(r, -r), (r, r), (-r, r), (-r, -r), (0.0, 0.0)]
    elif shape == "triangle":
        local = [(r, 0.0), (-r * 0.6, r * 0.9), (-r * 0.6, -r * 0.9), (0.0, 0.0)]
    elif shape == "asterisk":
        pts: list[tuple[float, float]] = []
        for k in range(6):
            ang = yaw + k * math.pi / 3.0 + (seed % 7) * 0.05
            pts.append((r * math.cos(ang), r * math.sin(ang)))
            pts.append((0.0, 0.0))
        return [(n0 + dn, e0 + de) for dn, de in pts]
    else:
        raise ValueError(f"unknown sweep shape {shape!r}")
    c, s = math.cos(yaw), math.sin(yaw)
    return [(n0 + dn * c - de * s, e0 + dn * s + de * c) for dn, de in local]


def path_length_m(waypoints: list[tuple[float, float]], pose: dict[str, float]) -> float:
    """Total Euclidean length of ``waypoints`` starting from ``pose``."""
    cur = (float(pose["n"]), float(pose["e"]))
    total = 0.0
    for wp in waypoints:
        total += math.hypot(wp[0] - cur[0], wp[1] - cur[1])
        cur = wp
    return total


def rover_state(tru: str) -> tuple[float, float, float, float, float] | None:
    """Return latest ``(sim_time, n, e, yaw_ned, speed_mps)`` from ``truth.jsonl``."""
    p = Path(tru)
    if not p.is_file():
        return None
    lines = p.read_text(encoding="utf-8", errors="replace").splitlines()
    pts: list[tuple[float, float, float, float]] = []
    for line in reversed(lines[-20:]):
        if not line.strip():
            continue
        try:
            rec = json.loads(line)
        except json.JSONDecodeError:
            continue
        r = rec.get("rover")
        if r is not None:
            pts.append((float(rec["sim_time"]), float(r["n"]), float(r["e"]), float(r["yaw_ned"])))
            if len(pts) >= 2:
                break
    if not pts:
        return None
    t1, n1, e1, yaw1 = pts[0]
    speed = 0.0
    if len(pts) >= 2:
        t0, n0, e0, _ = pts[1]
        dt = t1 - t0
        if dt > 1e-4:
            speed = math.hypot(n1 - n0, e1 - e0) / dt
    return t1, n1, e1, yaw1, speed


class Sticks:
    """Send rover RC frames to the SITL RC port."""

    def __init__(self, host: str = "127.0.0.1", port: int = SIM_RC_PORT) -> None:
        """Open a UDP socket to the SITL RC port."""
        self._udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._addr = (host, port)

    def send(self, steer: float, throttle: float) -> None:
        """Send normalized ``steer`` / ``throttle`` in ``[-1, 1]`` on channels 1 and 3."""
        ch = [PWM_UNSET] * CHANNEL_COUNT
        ch[0] = axis_to_pwm(max(-1.0, min(1.0, steer)))
        ch[2] = axis_to_pwm(max(-1.0, min(1.0, throttle)))
        self._udp.sendto(rc_packet(ch), self._addr)

    def stop(self) -> None:
        """Send neutral sticks."""
        self.send(0.0, 0.0)

    def close(self) -> None:
        """Close the UDP socket."""
        self._udp.close()


def _compute_sticks(
    n: float, e: float, yaw: float, speed: float, target: tuple[float, float], target_speed: float
) -> tuple[float, float]:
    dn, de = target[0] - n, target[1] - e
    err_yaw = _wrap_pi(math.atan2(de, dn) - yaw)
    steer = max(-MAX_STEER, min(MAX_STEER, KP_HEADING * err_yaw))
    throttle = max(0.0, min(MAX_THROTTLE, 0.25 + KP_SPEED * (target_speed - speed)))
    return steer, throttle


def wait_sim(tru: str, duration_s: float, stop_when: Callable[[], bool]) -> None:
    """Wait ``duration_s`` in simulation time using ``truth.jsonl``."""
    st0 = rover_state(tru)
    t0 = st0[0] if st0 else 0.0
    deadline = time.monotonic() + max(duration_s * 3.0, 30.0)
    while not stop_when() and time.monotonic() < deadline:
        st = rover_state(tru)
        if st and st[0] - t0 >= duration_s:
            return
        time.sleep(0.1)


def _drive_waypoints(
    waypoints: list[tuple[float, float]],
    speed_mps: float,
    stop_at_waypoints: bool,
    stop_s: float,
    tru: str,
    stop_when: Callable[[], bool],
    sticks: Sticks,
) -> None:
    period = 1.0 / RC_HZ
    for wp in waypoints:
        deadline = time.monotonic() + 180.0
        while not stop_when() and time.monotonic() < deadline:
            st = rover_state(tru)
            if st is None:
                time.sleep(0.05)
                continue
            _, n, e, yaw, speed = st
            if math.hypot(wp[0] - n, wp[1] - e) <= REACHED_M:
                break
            steer, throttle = _compute_sticks(n, e, yaw, speed, wp, speed_mps)
            sticks.send(steer, throttle)
            time.sleep(period)
        if stop_at_waypoints and not stop_when():
            sticks.stop()
            wait_sim(tru, stop_s, stop_when)
    sticks.stop()


def apply_drive(
    drive_cfg: dict[str, Any],
    pose: dict[str, float],
    tru: str,
    stop_when: Callable[[], bool],
    sticks: Sticks,
    run: dict[str, Any],
    rows: list[dict[str, float]] | None = None,
    rc_path: str = "",
) -> None:
    """Execute RC replay, closed-path waypoints, or single forward leg."""
    if rows is not None:
        run["rc_file"] = rc_path
        t0 = time.monotonic()
        for row in rows:
            if stop_when():
                break
            target_t = float(row.get("t", 0.0))
            while not stop_when() and time.monotonic() - t0 < target_t:
                time.sleep(0.02)
            sticks.send(float(row.get("steer", 0.0)), float(row.get("throttle", 0.0)))
        sticks.stop()
        return

    waypoints = drive_cfg.get("waypoints")
    if not waypoints:
        waypoints = [forward_target(pose, float(drive_cfg.get("distance_m", 4.0)))]
    _drive_waypoints(
        waypoints,
        float(drive_cfg.get("speed_mps", 1.5)),
        bool(drive_cfg.get("stop_at_waypoints", False)),
        float(drive_cfg.get("stop_s", TIP_WAIT_S)),
        tru,
        stop_when,
        sticks,
    )
