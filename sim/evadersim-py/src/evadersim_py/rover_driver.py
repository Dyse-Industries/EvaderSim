"""Car RC stick output for the track procedure."""

from __future__ import annotations

import json
import math
import socket
import threading
import time
from collections import deque
from collections.abc import Callable, Iterator
from contextlib import contextmanager, nullcontext
from pathlib import Path
from typing import Any, TextIO

from evader_operator.channel_map import CHANNEL_COUNT, PWM_UNSET, axis_to_pwm, rc_packet
from evadersim_py.harness_jsonl import load

ROVER_RC = ("127.0.0.1", 5511)
STEER_CH, THROTTLE_CH, MODE_CH, MODE_POS1 = 1, 3, 8, 1165
STEER_GAIN = 1.5
SPEED_KP, SPEED_KI, THROTTLE_MAX = 0.3, 0.3, 0.8
# Throttle may drop to zero with full steer (a coasting turn): ugv_sim.parm sets
# ARMING_RUDDER 0, so that stick corner no longer disarms the rover.
# Stop-and-go paths (asterisk): at each waypoint, brake with reverse throttle until the
# truth speed falls below STOP_SPEED_MPS (or BRAKE_LIMIT_S of sim time passes), then hold
# neutral for STOP_DWELL_S before the next leg.
BRAKE_THROTTLE = -0.6
STOP_SPEED_MPS = 0.15
BRAKE_LIMIT_S = 4.0
STOP_DWELL_S = 1.0
ARRIVE_M = 1.0
RUNAWAY_M = 100.0
LEG_LIMIT_S = 60.0
# Abort a leg when the car has not moved this far within IDLE_SIM_S of sim time
# (or when sim time itself has not advanced for SIM_STALL_WALL_S of wall time).
IDLE_PROGRESS_M = 0.5
IDLE_SIM_S = 20.0
SIM_STALL_WALL_S = 30.0
NO_TRUTH_WALL_S = 30.0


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


def _rotate(north: float, east: float, yaw_rad: float) -> tuple[float, float]:
    """Rotate a north/east offset by yaw_rad (from north toward east)."""
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    return c * north - s * east, s * north + c * east


def _wrap_pi(angle: float) -> float:
    """Wrap an angle in radians to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def path_waypoints(
    shape: str, size_m: float, pose: dict[str, float], seed: int
) -> list[list[float]]:
    """Closed-path targets in north/east for a sweep shape.

    ``size_m`` is the characteristic length (rectangle side, triangle side, asterisk
    spoke length). ``seed`` rotates the pattern by ``seed * π/4``.
    """
    if size_m <= 0:
        raise ValueError(f"SWEEP_SIZE_M must be positive, got {size_m}")
    yaw = math.radians(pose["yaw_deg"]) + seed * (math.pi / 4.0)
    cn, ce = float(pose["n"]), float(pose["e"])
    pts: list[tuple[float, float]]
    if shape == "rectangle":
        half = size_m / 2.0
        local = ((half, half), (half, -half), (-half, -half), (-half, half))
        pts = [_rotate(n, e, yaw) for n, e in local]
        pts.append(pts[0])
    elif shape == "triangle":
        r = size_m / math.sqrt(3.0)
        local = tuple(
            (r * math.cos(a), r * math.sin(a))
            for a in (
                math.pi / 2.0,
                math.pi / 2.0 + 2.0 * math.pi / 3.0,
                math.pi / 2.0 + 4.0 * math.pi / 3.0,
            )
        )
        pts = [_rotate(n, e, yaw) for n, e in local]
        pts.append(pts[0])
    elif shape == "asterisk":
        pts = []
        for k in range(3):
            ray = yaw + k * (math.pi / 3.0)
            tip_n, tip_e = _rotate(size_m, 0.0, ray)
            pts.append((tip_n, tip_e))
            pts.append((0.0, 0.0))
    else:
        raise ValueError(f"unknown SWEEP_SHAPE {shape!r}; expected rectangle|triangle|asterisk")
    return [[cn + n, ce + e] for n, e in pts]


def path_length_m(waypoints: list[list[float]], start: dict[str, float]) -> float:
    """Polyline length from start through waypoints (meters)."""
    total = 0.0
    prev_n, prev_e = float(start["n"]), float(start["e"])
    for north, east in waypoints:
        total += math.hypot(north - prev_n, east - prev_e)
        prev_n, prev_e = north, east
    return total


def leg_limit_sim_s(dist_m: float, speed_mps: float) -> float:
    """Sim-time budget for one leg from path length and commanded speed."""
    return max(LEG_LIMIT_S, float(dist_m) / max(float(speed_mps), 0.1) + 30.0)


class TruthTailer:
    """Incrementally tail truth.jsonl for O(1) rover_state lookups."""

    def __init__(self, path: str, maxlen: int = 64) -> None:
        """Open a truth.jsonl path and keep the last ``maxlen`` car states."""
        self._path = Path(path)
        self._fh: TextIO | None = None
        self._ino: int | None = None
        self._rows: deque[tuple[float, dict[str, float]]] = deque(maxlen=maxlen)

    def close(self) -> None:
        """Close the file handle if open."""
        if self._fh is not None:
            self._fh.close()
            self._fh = None
            self._ino = None

    def __enter__(self) -> TruthTailer:
        """Enter a context that closes the tailer on exit."""
        return self

    def __exit__(self, *_exc: object) -> None:
        """Close on context exit."""
        self.close()

    def _reopen(self) -> None:
        self.close()
        self._rows.clear()
        if not self._path.is_file():
            return
        st = self._path.stat()
        self._fh = self._path.open("r", encoding="utf-8")
        self._ino = st.st_ino

    def _poll(self) -> None:
        try:
            st = self._path.stat()
        except FileNotFoundError:
            self.close()
            self._rows.clear()
            return
        if self._fh is not None:
            try:
                pos = self._fh.tell()
            except ValueError:
                pos = 0
            if st.st_ino != self._ino or st.st_size < pos:
                self._reopen()
        if self._fh is None:
            if not self._path.is_file():
                return
            self._reopen()
            if self._fh is None:
                return
        while True:
            pos = self._fh.tell()
            line = self._fh.readline()
            if not line.endswith("\n"):
                self._fh.seek(pos)
                break
            if stripped := line.strip():
                row = json.loads(stripped)
                if "rover" in row:
                    self._rows.append((float(row["sim_time"]), row["rover"]))

    def state(self) -> tuple[float, dict[str, float], float] | None:
        """Latest (sim_time, car pose, speed over the last 0.1 s)."""
        self._poll()
        if len(self._rows) < 2:
            return None
        t, car = self._rows[-1]
        t0, c0 = self._rows[0]
        for older_t, older_car in reversed(self._rows):
            if t - older_t >= 0.1:
                t0, c0 = older_t, older_car
                break
        dt = t - t0
        speed = math.hypot(car["n"] - c0["n"], car["e"] - c0["e"]) / dt if dt > 0 else 0.0
        return t, car, speed


@contextmanager
def _tailer_ctx(tru: str, tailer: TruthTailer | None) -> Iterator[TruthTailer]:
    """Yield ``tailer`` or an owned TruthTailer that closes on exit."""
    if tailer is not None:
        with nullcontext(tailer) as owned:
            yield owned
        return
    with TruthTailer(tru) as owned:
        yield owned


def rover_state(path: str) -> tuple[float, dict[str, float], float] | None:
    """One-shot (sim time, rover pose, speed over the last 0.1 s) from a truth file."""
    rows = [r for r in load(path) if "rover" in r]
    if len(rows) < 2:
        return None
    t, pose = rows[-1]["sim_time"], rows[-1]["rover"]
    t0, c0 = rows[0]["sim_time"], rows[0]["rover"]
    for older in reversed(rows):
        if t - older["sim_time"] >= 0.1:
            t0, c0 = older["sim_time"], older["rover"]
            break
    dt = t - t0
    speed = math.hypot(pose["n"] - c0["n"], pose["e"] - c0["e"]) / dt if dt > 0 else 0.0
    return t, pose, speed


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
            self.sock.sendto(rc_packet(pwm), ROVER_RC)
            time.sleep(0.02)

    def set(self, steer: float, throttle: float) -> None:
        """Set the steering and throttle the sender transmits."""
        self.steer, self.throttle = steer, throttle

    def stop(self) -> None:
        """Zero the sticks and keep sending idle frames before stopping.

        SITL latches the last RC packet. Stopping the sender while throttle is
        non-zero leaves the car creeping for the rest of the follow.
        """
        self.set(0.0, 0.0)
        time.sleep(0.5)
        self.running = False


class _LegWatchdog:
    """Abort checks for a single drive leg."""

    def __init__(
        self,
        geofence: dict[str, float],
        target: list[float],
        run: dict[str, Any],
        leg_limit_sim_s: float = LEG_LIMIT_S,
    ) -> None:
        self._geofence = geofence
        self._target = target
        self._run = run
        self._leg_limit_sim_s = float(leg_limit_sim_s)
        now = time.monotonic()
        self._truth_deadline = now + NO_TRUTH_WALL_S
        self._last_sim_t: float | None = None
        self._last_sim_wall = now
        self._leg_start_sim: float | None = None
        self._anchor_t: float | None = None
        self._anchor_n = 0.0
        self._anchor_e = 0.0

    def check_no_truth(self) -> bool:
        """Return True if truth has timed out."""
        if time.monotonic() > self._truth_deadline:
            self._run["no_progress"] = {"reason": "no_car_truth", "wall_s": NO_TRUTH_WALL_S}
            return True
        return False

    def check_progress(self, t: float, car: dict[str, float]) -> bool:
        """Return True if the leg should abort (sim stall, runaway, idle, or leg timeout)."""
        now = time.monotonic()
        self._truth_deadline = now + NO_TRUTH_WALL_S
        if self._leg_start_sim is None:
            self._leg_start_sim = t
        elif t - self._leg_start_sim >= self._leg_limit_sim_s:
            self._run.setdefault(
                "no_progress",
                {"reason": "leg_timeout", "sim_s": self._leg_limit_sim_s},
            )
            return True

        if self._last_sim_t is not None and t <= self._last_sim_t + 1e-9:
            if now - self._last_sim_wall > SIM_STALL_WALL_S:
                self._run["sim_stalled"] = {"sim_time": t, "wall_s": SIM_STALL_WALL_S}
                return True
        else:
            self._last_sim_t = t
            self._last_sim_wall = now

        origin = self._geofence
        if math.hypot(car["n"] - origin["n"], car["e"] - origin["e"]) > RUNAWAY_M:
            self._run["left_area"] = {"sim_time": t, "n": car["n"], "e": car["e"]}
            return True

        if self._anchor_t is None:
            self._anchor_t, self._anchor_n, self._anchor_e = t, float(car["n"]), float(car["e"])
        else:
            moved = math.hypot(car["n"] - self._anchor_n, car["e"] - self._anchor_e)
            if moved >= IDLE_PROGRESS_M:
                self._anchor_t, self._anchor_n, self._anchor_e = t, float(car["n"]), float(car["e"])
            elif t - self._anchor_t >= IDLE_SIM_S:
                self._run["no_progress"] = {
                    "reason": "car_idle",
                    "sim_time": t,
                    "idle_sim_s": IDLE_SIM_S,
                    "moved_m": moved,
                    "target": list(self._target),
                }
                return True
        return False


def _compute_sticks(
    car: dict[str, float],
    target: list[float],
    speed_ref: float,
    speed_now: float,
    dt: float,
    integ: float,
) -> tuple[float, float, float]:
    """Compute (steer, throttle, updated_integ) toward target."""
    dn, de = target[0] - car["n"], target[1] - car["e"]
    err = _wrap_pi(math.atan2(de, dn) - car["yaw_ned"])
    v_target = speed_ref * max(0.3, math.cos(err))
    integ = min(max(integ + (v_target - speed_now) * dt, 0.0), THROTTLE_MAX / SPEED_KI)
    throttle = SPEED_KP * (v_target - speed_now) + SPEED_KI * integ
    steer = max(-1.0, min(1.0, STEER_GAIN * err))
    throttle = min(max(throttle, 0.0), THROTTLE_MAX)
    return steer, throttle, integ


def brake_to_stop(
    sticks: Sticks,
    tru: str,
    tailer: TruthTailer,
    stop: Callable[[], bool],
    run: dict[str, Any],
) -> dict[str, float] | None:
    """Brake with reverse throttle until the rover is nearly stopped, then hold neutral.

    Truth speed is unsigned, so braking ends at the first sample below STOP_SPEED_MPS,
    before reverse throttle can drive the rover backwards. Returns the stop record
    (sim time, speed at the start, braking time), or None when truth never arrived.
    """
    t_start: float | None = None
    v_start = 0.0
    deadline = time.monotonic() + NO_TRUTH_WALL_S
    while not stop():
        state = tailer.state()
        if state is None:
            if time.monotonic() > deadline:
                break
            time.sleep(0.02)
            continue
        t, _car, speed = state
        if t_start is None:
            t_start, v_start = t, speed
        if speed < STOP_SPEED_MPS or t - t_start >= BRAKE_LIMIT_S:
            sticks.set(0.0, 0.0)
            wait_sim(tru, STOP_DWELL_S, stop=stop, tailer=tailer, run=run)
            return {
                "sim_time": t_start,
                "speed_mps": round(v_start, 3),
                "brake_s": round(t - t_start, 3),
                "stopped": speed < STOP_SPEED_MPS,
            }
        sticks.set(0.0, BRAKE_THROTTLE)
        time.sleep(0.02)
    sticks.set(0.0, 0.0)
    return None


def drive_leg(  # noqa: PLR0913
    sticks: Sticks,
    tru: str,
    target: list[float],
    speed: float,
    geofence: dict[str, float],
    run: dict[str, Any],
    stop: Callable[[], bool],
    tailer: TruthTailer | None = None,
    leg_limit_sim_s: float = LEG_LIMIT_S,
    allow: Callable[[], bool] | None = None,
) -> bool:
    """Steer to one point from truth. Returns True on arrival.

    When ``allow`` is set and returns False (rover arm DISARM), hold idle sticks and
    do not advance the idle/leg watchdog until allow is true again.
    """
    with _tailer_ctx(tru, tailer) as owned:
        watchdog = _LegWatchdog(geofence, target, run, leg_limit_sim_s=leg_limit_sim_s)
        integ, t_prev = 0.0, None
        while not stop():
            if allow is not None and not allow():
                sticks.set(0.0, 0.0)
                time.sleep(0.02)
                continue
            state = owned.state()
            if state is None:
                if watchdog.check_no_truth():
                    return False
                time.sleep(0.02)
                continue
            t, car, speed_now = state
            if watchdog.check_progress(t, car):
                return False
            if math.hypot(target[0] - car["n"], target[1] - car["e"]) < ARRIVE_M:
                return True
            dt = 0.0 if t_prev is None else t - t_prev
            t_prev = t
            steer, throttle, integ = _compute_sticks(car, target, speed, speed_now, dt, integ)
            sticks.set(steer, throttle)
            time.sleep(0.02)
        return False


def replay(
    sticks: Sticks,
    rows: list[dict[str, float]],
    tru: str,
    stop: Callable[[], bool],
    tailer: TruthTailer | None = None,
    run: dict[str, Any] | None = None,
) -> bool:
    """Play a stick trace. Returns True only when every row was applied."""
    if not any("t" in row for row in rows):
        for row in rows:
            if stop():
                return False
            sticks.set(float(row["steer"]), float(row["throttle"]))
            time.sleep(0.02)
        return True
    with _tailer_ctx(tru, tailer) as owned:
        now = time.monotonic()
        truth_deadline = now + NO_TRUTH_WALL_S
        last_sim_t: float | None = None
        last_sim_wall = now
        t0 = None
        index = 0
        while index < len(rows):
            if stop():
                return False
            state = owned.state()
            if state is None:
                if time.monotonic() > truth_deadline:
                    if run is not None:
                        run["no_progress"] = {
                            "reason": "no_car_truth",
                            "wall_s": NO_TRUTH_WALL_S,
                        }
                    return False
                time.sleep(0.02)
                continue
            t = state[0]
            wall = time.monotonic()
            truth_deadline = wall + NO_TRUTH_WALL_S
            if last_sim_t is not None and t <= last_sim_t + 1e-9:
                if wall - last_sim_wall > SIM_STALL_WALL_S:
                    if run is not None:
                        run["sim_stalled"] = {"sim_time": t, "wall_s": SIM_STALL_WALL_S}
                    return False
            else:
                last_sim_t = t
                last_sim_wall = wall
            t0 = t if t0 is None else t0
            elapsed = t - t0
            while index < len(rows) and rows[index]["t"] <= elapsed:
                sticks.set(float(rows[index]["steer"]), float(rows[index]["throttle"]))
                index += 1
            time.sleep(0.02)
        return index == len(rows)


def wait_sim(
    tru: str,
    seconds: float,
    stop: Callable[[], bool] | None = None,
    tailer: TruthTailer | None = None,
    wall_timeout_s: float = 60.0,
    run: dict[str, Any] | None = None,
) -> None:
    """Wait for seconds of truth sim time, bounded by stop() and wall_timeout_s."""
    if seconds <= 0:
        return
    budget = max(wall_timeout_s, seconds * 10.0)
    deadline = time.monotonic() + budget
    with _tailer_ctx(tru, tailer) as owned:
        target: float | None = None
        while time.monotonic() < deadline:
            if stop is not None and stop():
                return
            state = owned.state()
            if state is None:
                time.sleep(0.05)
                continue
            if target is None:
                target = state[0] + seconds
            if state[0] >= target:
                return
            time.sleep(0.05)
        if run is not None:
            run["sim_stalled"] = {"reason": "wait_sim_timeout", "wall_s": budget}


def apply_drive(  # noqa: PLR0913
    drive: dict[str, Any],
    pose: dict[str, float],
    tru: str,
    done: Callable[[], bool],
    sticks: Sticks,
    run: dict[str, Any],
    rows: list[dict[str, float]] | None = None,
    rc_path: str = "",
    allow: Callable[[], bool] | None = None,
) -> None:
    """Play the RC rows, follow sweep waypoints, or steer one leg ahead of start.

    With ``drive["stop_at_waypoints"]`` the rover brakes to a stop at every waypoint
    (stop-and-go); the stops are recorded in ``run["stops"]``.
    """
    with TruthTailer(tru) as tailer:
        if rows is not None:
            run["rc_file"] = rc_path
            run["rc_rows"] = len(rows)
            run["trace_complete"] = replay(sticks, rows, tru, done, tailer=tailer, run=run)
            return
        speed = float(drive["speed_mps"])
        waypoints = drive.get("waypoints")
        if waypoints:
            run["path_waypoints"] = len(waypoints)
            stop_at_waypoints = bool(drive.get("stop_at_waypoints"))
            stops: list[dict[str, float]] = []
            arrived = 0
            prev_n, prev_e = float(pose["n"]), float(pose["e"])
            for target in waypoints:
                if done():
                    break
                tgt = list(target)
                dist_m = math.hypot(tgt[0] - prev_n, tgt[1] - prev_e)
                if drive_leg(
                    sticks,
                    tru,
                    tgt,
                    speed,
                    pose,
                    run,
                    done,
                    tailer=tailer,
                    leg_limit_sim_s=leg_limit_sim_s(dist_m, speed),
                    allow=allow,
                ):
                    arrived += 1
                    prev_n, prev_e = tgt[0], tgt[1]
                    if stop_at_waypoints:
                        record = brake_to_stop(sticks, tru, tailer, done, run)
                        if record is not None:
                            stops.append(record)
                else:
                    break
            run["legs_arrived"] = arrived
            if stop_at_waypoints:
                run["stops"] = stops
        else:
            dist_m = float(drive["distance_m"])
            target = forward_target(pose["n"], pose["e"], pose["yaw_deg"], dist_m)
            run["leg_arrived"] = drive_leg(
                sticks,
                tru,
                target,
                speed,
                pose,
                run,
                done,
                tailer=tailer,
                leg_limit_sim_s=leg_limit_sim_s(dist_m, speed),
                allow=allow,
            )
        sticks.set(0.0, 0.0)
        wait_sim(tru, float(drive.get("stop_s", 0)), stop=done, tailer=tailer, run=run)
