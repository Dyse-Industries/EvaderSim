"""Car RC stick output for the track procedure."""

from __future__ import annotations

import json
import math
import socket
import threading
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

from evader_web_ui.channel_map import CHANNEL_COUNT, PWM_UNSET, axis_to_pwm, rc_packet

from evader_sim_py.record import load

CAR_RC = ("127.0.0.1", 5511)
STEER_CH, THROTTLE_CH, MODE_CH, MODE_POS1 = 1, 3, 8, 1165
STEER_GAIN = 1.5
SPEED_KP, SPEED_KI, THROTTLE_MAX = 0.3, 0.3, 0.8
ARRIVE_M = 1.0
RUNAWAY_M = 100.0
LEG_LIMIT_S = 60


def load_rc(path: Path) -> list[dict[str, float]]:
    """Stick rows as JSONL. Each has steer and throttle. t, when present, is on every row."""
    text = path.read_text()
    if text.lstrip().startswith("["):
        raise ValueError(f"{path} is a JSON array; use JSONL (one object per line)")
    rows = [json.loads(line) for line in text.splitlines() if line.strip()]
    if not rows:
        raise ValueError(f"{path} has no RC rows")
    for row in rows:
        if "steer" not in row or "throttle" not in row:
            raise ValueError("each RC row needs steer and throttle")
    timed = ["t" in row for row in rows]
    if any(timed) and not all(timed):
        raise ValueError("either every RC row has t, or none do")
    if all(timed) and any(rows[i]["t"] > rows[i + 1]["t"] for i in range(len(rows) - 1)):
        raise ValueError("RC times go backwards")
    return rows


def forward_target(north: float, east: float, heading_deg: float, distance_m: float) -> list[float]:
    """A point distance_m ahead of the start, heading degrees from north."""
    yaw = math.radians(heading_deg)
    return [north + distance_m * math.cos(yaw), east + distance_m * math.sin(yaw)]


def car_state(path: str) -> tuple[float, dict[str, float], float] | None:
    """Latest (sim time, car pose, speed over the last 0.1 s) from the truth file."""
    rows = [r for r in load(path) if "car" in r]
    if len(rows) < 2:
        return None
    t, car = rows[-1]["sim_time"], rows[-1]["car"]
    t0, c0 = rows[0]["sim_time"], rows[0]["car"]
    for older in reversed(rows):
        if t - older["sim_time"] >= 0.1:
            t0, c0 = older["sim_time"], older["car"]
            break
    dt = t - t0
    speed = math.hypot(car["n"] - c0["n"], car["e"] - c0["e"]) / dt if dt > 0 else 0.0
    return t, car, speed


class Sticks:
    """Car RC packets at 50 Hz. Mode stays at position 1. Steering and throttle are stick units."""

    def __init__(self) -> None:
        """Open the car RC socket and start sending."""
        self.steer, self.throttle = 0.0, 0.0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.running = True
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self) -> None:
        while self.running:
            pwm = [PWM_UNSET] * CHANNEL_COUNT
            pwm[STEER_CH - 1] = axis_to_pwm(self.steer)
            pwm[THROTTLE_CH - 1] = axis_to_pwm(self.throttle)
            pwm[MODE_CH - 1] = MODE_POS1
            self.sock.sendto(rc_packet(pwm), CAR_RC)
            time.sleep(0.02)

    def set(self, steer: float, throttle: float) -> None:
        """Set the steering and throttle the sender transmits."""
        self.steer, self.throttle = steer, throttle

    def stop(self) -> None:
        """Zero the sticks and stop sending."""
        self.set(0.0, 0.0)
        time.sleep(0.05)
        self.running = False


def drive_leg(
    sticks: Sticks,
    tru: str,
    target: list[float],
    speed: float,
    start: dict[str, float],
    run: dict[str, Any],
    stop: Callable[[], bool],
) -> bool:
    """Steer to one point from truth. Returns True on arrival."""
    integ, t_prev = 0.0, None
    end = time.time() + LEG_LIMIT_S
    while time.time() < end:
        if stop():
            return False
        state = car_state(tru)
        if state is None:
            time.sleep(0.02)
            continue
        t, car, speed_now = state
        if math.hypot(car["n"] - start["n"], car["e"] - start["e"]) > RUNAWAY_M:
            run["left_area"] = {"sim_time": t, "n": car["n"], "e": car["e"]}
            return False
        dn, de = target[0] - car["n"], target[1] - car["e"]
        if math.hypot(dn, de) < ARRIVE_M:
            return True
        err = math.atan2(
            math.sin(math.atan2(de, dn) - car["yaw_ned"]),
            math.cos(math.atan2(de, dn) - car["yaw_ned"]),
        )
        v_target = speed * max(0.3, math.cos(err))
        dt = 0.0 if t_prev is None else t - t_prev
        t_prev = t
        integ = min(max(integ + (v_target - speed_now) * dt, 0.0), THROTTLE_MAX / SPEED_KI)
        throttle = SPEED_KP * (v_target - speed_now) + SPEED_KI * integ
        sticks.set(max(-1.0, min(1.0, STEER_GAIN * err)), min(max(throttle, 0.0), THROTTLE_MAX))
        time.sleep(0.02)
    return False


def replay(
    sticks: Sticks, rows: list[dict[str, float]], tru: str, stop: Callable[[], bool]
) -> None:
    """Play a stick trace. Timed rows use sim seconds from the first truth sample."""
    if not any("t" in row for row in rows):
        for row in rows:
            if stop():
                return
            sticks.set(float(row["steer"]), float(row["throttle"]))
            time.sleep(0.02)
        return
    t0 = None
    index = 0
    while index < len(rows):
        if stop():
            return
        state = car_state(tru)
        if state is None:
            time.sleep(0.02)
            continue
        t0 = state[0] if t0 is None else t0
        elapsed = state[0] - t0
        while index < len(rows) and rows[index]["t"] <= elapsed:
            sticks.set(float(rows[index]["steer"]), float(rows[index]["throttle"]))
            index += 1
        time.sleep(0.02)


def wait_sim(tru: str, seconds: float) -> None:
    """Wait for seconds of truth sim time, or wall time if truth is empty."""
    state = car_state(tru)
    if state is None:
        time.sleep(seconds)
        return
    target = state[0] + seconds
    while True:
        state = car_state(tru)
        if state and state[0] >= target:
            return
        time.sleep(0.05)


def apply_drive(
    drive: dict[str, Any],
    pose: dict[str, float],
    tru: str,
    done: Callable[[], bool],
    sticks: Sticks,
    run: dict[str, Any],
    rows: list[dict[str, float]] | None = None,
    rc_path: str = "",
) -> None:
    """Play the RC rows, or steer one leg ahead of the start pose."""
    if rows is not None:
        run["rc_file"] = rc_path
        run["rc_rows"] = len(rows)
        replay(sticks, rows, tru, done)
        run["trace_complete"] = True
        return
    target = forward_target(pose["n"], pose["e"], pose["yaw_deg"], float(drive["distance_m"]))
    run["leg_arrived"] = drive_leg(sticks, tru, target, float(drive["speed_mps"]), pose, run, done)
    sticks.set(0.0, 0.0)
    wait_sim(tru, float(drive.get("stop_s", 0)))
