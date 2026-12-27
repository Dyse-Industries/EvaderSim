"""Pure-pursuit lead kinematic adversaries and Gazebo pose driver (sim-only, no ROS)."""

from __future__ import annotations

import argparse
import json
import logging
import math
import queue
import sys
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

from evadersim_py.gz.spectator_camera import set_model_pose

log = logging.getLogger(__name__)


def default_adversaries(
    count: int = 2, *, speed_mps: float = 1.0, lead_time_s: float = 0.8
) -> tuple[dict[str, Any], ...]:
    """Build ``count`` pure-pursuit lead adversary specs south of the pad."""
    if count <= 0:
        return ()
    if count == 1:
        easts = [-4.0]
    else:
        half = max(4.0, 1.5 * (count - 1))
        easts = [round(-half + 2.0 * half * i / (count - 1), 4) for i in range(count)]
    return tuple(
        {
            "name": f"adversary_{i}",
            "n": -5.0,
            "e": e,
            "speed_mps": float(speed_mps),
            "lead_time_s": float(lead_time_s),
            "activate_move_m": 0.15,
        }
        for i, e in enumerate(easts)
    )


def load_adversaries(scenario_path: str | Path) -> tuple[dict[str, Any], ...]:
    """Load adversary spec dicts from ``scenario.json`` when present."""
    path = Path(scenario_path)
    if not path.is_file():
        return ()
    raw = json.loads(path.read_text(encoding="utf-8")).get("adversaries") or ()
    return tuple(
        {**dict(a), "name": str(a.get("name") or f"adversary_{i}").strip() or f"adversary_{i}"}
        for i, a in enumerate(raw)
    )


def pure_pursuit_lead_step(
    adv_xy: tuple[float, float],
    adv_yaw: float,
    rover_xy: tuple[float, float],
    rover_vel: tuple[float, float],
    *,
    speed_mps: float,
    lead_time_s: float,
    dt_s: float,
) -> tuple[float, float, float]:
    """Step one holonomic adversary toward the rover's time-to-go-clamped lead point in ENU."""
    ax, ay = adv_xy
    if dt_s <= 0.0 or speed_mps <= 0.0:
        return ax, ay, adv_yaw
    rx, ry = rover_xy
    tau = min(max(0.0, lead_time_s), math.hypot(rx - ax, ry - ay) / max(speed_mps, 1e-6))
    dx = (rx + tau * rover_vel[0]) - ax
    dy = (ry + tau * rover_vel[1]) - ay
    dist = math.hypot(dx, dy)
    if dist <= 1e-9:
        return ax, ay, adv_yaw
    scale = min(speed_mps * dt_s, dist) / dist
    return ax + scale * dx, ay + scale * dy, math.atan2(dy, dx)


class AdversarySwarm:
    """Simulation-time pure-pursuit lead stepper over a sequence of adversary specs."""

    def __init__(self, specs: Sequence[Mapping[str, Any]], *, vel_tau_s: float = 0.10) -> None:
        """Initialize each adversary at its ENU ``(e, n)`` spawn."""
        self.specs = tuple(dict(s) for s in specs)
        self._vel_tau_s = float(vel_tau_s)
        self.poses: dict[str, tuple[float, float, float]] = {
            str(s["name"]): (
                float(s.get("e", -4.0)),
                float(s.get("n", -5.0)),
                math.pi / 2.0 - math.radians(float(s.get("yaw_deg", 0.0))),
            )
            for s in self.specs
        }
        self._active = {str(s["name"]): float(s.get("activate_move_m", 0.15)) <= 0.0 for s in specs}
        self._spawn_xy: tuple[float, float] | None = None
        self._prev_rover: tuple[float, float, float] | None = None
        self._vel_xy = (0.0, 0.0)
        self._last_t: float | None = None

    def step(
        self, sim_time_s: float, rover_xy: tuple[float, float]
    ) -> dict[str, tuple[float, float, float]]:
        """Update rover ENU velocity and advance active adversaries to ``sim_time_s``."""
        if self._spawn_xy is None:
            self._spawn_xy = rover_xy
        disp = math.hypot(rover_xy[0] - self._spawn_xy[0], rover_xy[1] - self._spawn_xy[1])
        for s in self.specs:
            if disp >= float(s.get("activate_move_m", 0.15)):
                self._active[str(s["name"])] = True
        if self._prev_rover is not None and (dt_r := sim_time_s - self._prev_rover[0]) > 1e-6:
            vx = (rover_xy[0] - self._prev_rover[1]) / dt_r
            vy = (rover_xy[1] - self._prev_rover[2]) / dt_r
            spd = math.hypot(vx, vy)
            if spd > 15.0:
                vx, vy = vx * 15.0 / spd, vy * 15.0 / spd
            a = dt_r / (self._vel_tau_s + dt_r) if self._vel_tau_s > 0.0 else 1.0
            self._vel_xy = (
                (1.0 - a) * self._vel_xy[0] + a * vx,
                (1.0 - a) * self._vel_xy[1] + a * vy,
            )
        if self._prev_rover is None or sim_time_s > self._prev_rover[0]:
            self._prev_rover = (sim_time_s, rover_xy[0], rover_xy[1])
        if self._last_t is None or sim_time_s <= self._last_t:
            self._last_t = sim_time_s if self._last_t is None else self._last_t
            return dict(self.poses)
        dt = sim_time_s - self._last_t
        self._last_t = sim_time_s
        for s in self.specs:
            name = str(s["name"])
            if self._active[name]:
                ax, ay, yaw = self.poses[name]
                self.poses[name] = pure_pursuit_lead_step(
                    (ax, ay),
                    yaw,
                    rover_xy,
                    self._vel_xy,
                    speed_mps=float(s.get("speed_mps", 1.0)),
                    lead_time_s=float(s.get("lead_time_s", 0.8)),
                    dt_s=dt,
                )
        return dict(self.poses)


def main(argv: list[str] | None = None) -> int:
    """Subscribe to ``/world/<world>/pose/info`` and update Gazebo adversary poses."""
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--world", default="air_ground")
    ap.add_argument("--scenario", required=True)
    ap.add_argument("--rover", default="rover")
    ap.add_argument("--period", type=float, default=0.05)
    args = ap.parse_args(argv)
    specs = load_adversaries(args.scenario)
    if not specs:
        return 0

    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node

    swarm = AdversarySwarm(specs)
    inbox: queue.SimpleQueue[Any] = queue.SimpleQueue()
    node = Node()
    if not node.subscribe(Pose_V, f"/world/{args.world}/pose/info", inbox.put):
        return 1
    last_send = -1.0
    try:
        while True:
            try:
                msg = inbox.get(timeout=1.0)
            except queue.Empty:
                continue
            while not inbox.empty():
                msg = inbox.get_nowait()
            t_sim = float(msg.header.stamp.sec) + float(msg.header.stamp.nsec) * 1e-9
            rover = next((p for p in msg.pose if p.name == args.rover), None)
            if (
                rover is None
                or t_sim <= 0.0
                or (last_send >= 0.0 and t_sim - last_send < args.period)
            ):
                continue
            last_send = t_sim
            for name, (x, y, yaw) in swarm.step(
                t_sim, (float(rover.position.x), float(rover.position.y))
            ).items():
                set_model_pose(node, args.world, name, (x, y, 0.0, 0.0, 0.0, yaw))
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
