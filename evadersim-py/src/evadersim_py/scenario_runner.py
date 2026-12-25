"""In-container SITL scenario runner. Reads ``scenario.json`` and writes ``run.json``."""

from __future__ import annotations

import json
import logging
import os
import sys
import threading
import time
from pathlib import Path
from typing import Any

from evader_py.goals import enu_drive
from evader_py.scenario import Scenario
from evadersim_py.mock_operator import path_length_m, rover_state
from evadersim_py.paths import require_run_directory
from evadersim_py.ros_flight import (
    GOAL_WAIT_S,
    Flight,
    arm_start,
    clock_is_running,
    clock_s,
    close_node,
    create_sim_node,
    wait_clock,
    wait_companion_health,
)
from evadersim_py.track_check import evaluate_tracking

log = logging.getLogger(__name__)

ROVER_ARM_BEFORE_DRIVE_S = 120.0


def rtf_from_truth(tru: str, t_wall_start: float, t_wall_end: float) -> dict[str, float]:
    """Compute simulation RTF from ``truth.jsonl`` and wall-clock bounds."""
    wall_span = t_wall_end - t_wall_start
    if wall_span <= 0.0:
        raise ValueError("non-positive wall_span")
    lines = Path(tru).read_text(encoding="utf-8", errors="replace").splitlines()
    times = [json.loads(ln)["sim_time"] for ln in lines if ln.strip()]
    if len(times) < 2:
        raise ValueError("insufficient truth.jsonl records for RTF")
    sim_span = float(times[-1]) - float(times[0])
    if sim_span <= 0.0:
        raise ValueError("non-positive sim_span in truth.jsonl")
    return {"rtf": sim_span / wall_span, "sim_span_s": sim_span, "wall_span_s": wall_span}


def _attach_rtf(run: dict[str, Any], tru: str, t_wall_start: float, t_wall_end: float) -> None:
    try:
        stats = rtf_from_truth(tru, t_wall_start, t_wall_end)
    except ValueError as exc:
        run["rtf_error"] = str(exc)
        return
    run["rtf"] = round(stats["rtf"], 3)
    run["sim_span_s"] = round(stats["sim_span_s"], 3)
    run["wall_span_s"] = round(stats["wall_span_s"], 3)
    raw = os.environ.get("MIN_EXPECTED_RTF", "").strip()
    if raw and stats["rtf"] < float(raw):
        run["min_expected_rtf"] = float(raw)
        run["rtf_fail"] = True


def _status_code(run: dict[str, Any]) -> int:
    if (
        run.get("rtf_fail")
        or run.get("lock_fail")
        or run.get("waypoint_fail")
        or run.get("quad_dist_fail")
    ):
        return 3
    if "disarmed" in run and not run["disarmed"]:
        return 3
    return 0 if run.get("stage") == "done" else 3


def _finish(run_dir: Path, run: dict[str, Any]) -> int:
    code = _status_code(run)
    run["status_code"] = code
    if code != 0 and "stopped_at" not in run and run.get("stage") not in (None, "done"):
        run["stopped_at"] = run["stage"]
    out = run_dir / "run.json"
    out.write_text(json.dumps(run, indent=2) + "\n", encoding="utf-8")
    log.info(json.dumps(run))
    return 0


def ordered_goals(goals: Any) -> list[dict[str, Any]]:
    """Scenario goals in timestamp order. Equal timestamps keep their listed order."""
    return sorted(goals, key=lambda goal: float(goal.get("timestamp") or 0.0))


def _wait_until(node: Any, origin_s: float, timestamp_s: float) -> bool:
    """Block until the node clock reaches ``origin_s + timestamp_s``.

    False means the clock stopped before the timestamp.
    """
    target = origin_s + max(0.0, timestamp_s)
    remain = target - clock_s(node)
    if remain <= 0.0:
        return True
    return wait_clock(node, lambda: clock_s(node) >= target, remain)


def _apply_tracking_check(
    tru: str,
    waypoints_ne: list[tuple[float, float]],
    run: dict[str, Any],
) -> bool:
    """Evaluate rover waypoint proximity/order and quad horizontal distance from truth."""
    res = evaluate_tracking(
        tru,
        waypoints_ne,
        run.get("drive_start_sim"),
        run.get("drive_end_sim"),
    )
    run["tracking_check"] = res
    if not res["waypoint_ok"]:
        run["waypoint_fail"] = True
        run.setdefault("stopped_at", "waypoint_proximity")
    if not res["quad_dist_ok"]:
        run["quad_dist_fail"] = True
        run.setdefault("stopped_at", "quad_distance")
    return bool(res["waypoint_ok"] and res["quad_dist_ok"])


def _finish_follow(node: Any, flight: Flight, run: dict[str, Any], *, ok: bool) -> None:
    """Cancel the follow goal and record the lock. ``ok`` is the goal loop's result."""
    flight.cancel_uav()
    if not wait_clock(node, lambda: flight.done, GOAL_WAIT_S):
        run.setdefault("stopped_at", "release")
    run.update(flight.lock.snapshot())
    if not flight.lock.ok:
        run["lock_fail"] = True
    if (
        ok
        and "stopped_at" not in run
        and not run.get("lock_fail")
        and not run.get("waypoint_fail")
        and not run.get("quad_dist_fail")
    ):
        run["stage"] = "done"


def _ensure_landed(flight: Flight, run: dict[str, Any]) -> None:
    """Land the quad if armed and record ``disarmed`` for the scenario verdict."""
    disarmed = flight.land_uav() if flight.armed else True
    run["disarmed"] = disarmed
    if not disarmed:
        run.setdefault("stopped_at", "land")


def _run_goals(scenario: Scenario, tru: str, run: dict[str, Any]) -> None:
    """Execute every scenario goal in timestamp order.

    Follow stays active while a later drive runs. A drive is still sent when
    the follow has already finished: the rover server admits it when the latch
    is clear and the trajectory is valid, then arms the rover and enables the
    drive. The executor spins on a background thread so goal responses
    resolve during the waits.
    """
    import rclpy
    from rclpy.executors import MultiThreadedExecutor

    rclpy.init()
    node = create_sim_node("scenario_runner")
    flight = Flight(node)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    follow_started = False
    try:
        if not clock_is_running(node):
            run["stopped_at"] = "clock"
            return
        if not wait_companion_health(node):
            run["stopped_at"] = "health"
            return
        origin = clock_s(node)
        failed = False
        for goal in ordered_goals(scenario.goals):
            if not _wait_until(node, origin, float(goal.get("timestamp") or 0.0)):
                run["stopped_at"] = "clock"
                failed = True
                break
            name = str(goal.get("name") or "")
            content = goal.get("content") or {}
            if name == "link":
                failed = not _link(flight, run)
            elif name == "set_latch":
                failed = not _set_latch(node, flight, content, run)
            elif name == "cancel":
                failed = not _cancel(node, flight, content, run)
            elif name == "hover_at":
                failed = not _hover(node, flight, content, run)
            elif name == "follow":
                failed = not _follow(flight, content, run)
                follow_started = follow_started or flight.goal_active or flight.done
            elif name == "drive_path":
                failed = not _drive(
                    node,
                    flight,
                    scenario.pose,
                    content,
                    tru,
                    run,
                    check_tracking=follow_started,
                )
            else:
                run["stage"] = f"unknown_goal:{name}"
                run["stopped_at"] = run["stage"]
                failed = True
            if failed:
                break
        if follow_started:
            _finish_follow(node, flight, run, ok=not failed)
        elif not failed and "stopped_at" not in run:
            run["stage"] = "done"
        _ensure_landed(flight, run)
    finally:
        close_node(executor, node)
        rclpy.try_shutdown()


def _link(flight: Flight, run: dict[str, Any]) -> bool:
    """The quad FCU link is up and both goal servers offer their actions."""
    run["stage"] = "link"
    if not flight.wait_servers(30.0):
        run["stopped_at"] = "link"
        return False
    return True


def _set_latch(node: Any, flight: Flight, content: dict[str, Any], run: dict[str, Any]) -> bool:
    """Publish one vehicle's operator latch and wait for the servers to take it."""
    vehicle = str(content.get("vehicle") or "")
    if vehicle not in ("uav", "ugv"):
        run["stopped_at"] = "set_latch"
        return False
    flight.set_operator_latch(vehicle, bool(content.get("held")))
    start = clock_s(node)
    if not wait_clock(node, lambda: clock_s(node) - start >= 0.5, 2.0):
        run["stopped_at"] = "set_latch"
        return False
    run["stage"] = f"latch_{vehicle}"
    expected = content.get("expect_phase")
    if expected:
        settled = start + 0.5
        if not wait_clock(node, lambda: flight.uav_goal_phase_s >= settled, 3.0):
            run["stopped_at"] = "flight_phase"
            return False
        run["flight_phase"] = flight.uav_goal_phase
        if flight.uav_goal_phase != str(expected):
            run["stopped_at"] = "flight_phase"
            return False
    return True


def _cancel(node: Any, flight: Flight, content: dict[str, Any], run: dict[str, Any]) -> bool:
    """Cancel the open drive or quad goal and require the canceled result."""
    target = str(content.get("goal") or "")
    if target not in ("drive", "uav"):
        run["stopped_at"] = "cancel"
        return False
    if target == "drive":
        flight.cancel_drive()
        if not flight.has_drive:
            run["stopped_at"] = "cancel"
            return False
        if not flight.drive_done and not wait_clock(node, lambda: flight.drive_done, GOAL_WAIT_S):
            run["stopped_at"] = "cancel"
            return False
        run["drive_status"] = flight.drive_status
        if not flight.drive_canceled():
            run["stopped_at"] = "cancel"
            return False
    else:
        flight.cancel_uav()
        if not flight.done and not wait_clock(node, lambda: flight.done, GOAL_WAIT_S):
            run["stopped_at"] = "cancel"
            return False
    run["stage"] = "cancel"
    return True


def _hover(node: Any, flight: Flight, content: dict[str, Any], run: dict[str, Any]) -> bool:
    """Send HoverAt and wait for it on the node clock. A timeout cancels the goal."""
    if not wait_clock(node, lambda: flight.connected and flight.uav_pose is not None, 60.0):
        run["stage"] = "uav_not_ready"
        return False
    started = flight.start_hover_at(
        z_m=float(content.get("z", 2.0)),
        hold_s=float(content.get("hold_s", 0.0)),
    )
    if content.get("expect") == "reject":
        run["stage" if not started else "stopped_at"] = "hover_at_rejected"
        return not started
    if not started:
        run["stage"] = "hover_at_rejected"
        return False
    run["stage"] = "hover_at"
    if not wait_clock(node, lambda: flight.done, 120.0):
        flight.cancel_uav()
        run["stopped_at"] = "hover_at"
        return False
    return True


def _follow(flight: Flight, content: dict[str, Any], run: dict[str, Any]) -> bool:
    """Start FollowRover, wait for feedback past ARM, then wait for the lock window."""
    run["stage"] = "follow_start"
    if not flight.start(duration_s=float(content.get("duration_s", 0.0))):
        run["stopped_at"] = "follow_start"
        return False
    run["stage"] = "arm_wait"
    if not arm_start(flight):
        run["stopped_at"] = "arm_wait"
        return False
    run["stage"] = "lock_wait"
    wait_clock(flight.node, lambda: flight.lock.acquired or flight.done, 60.0)
    if flight.done:
        run["stopped_at"] = "follow_ended"
        return False
    return True


def _publish_waypoints(node: Any, xs: list[float], ys: list[float]) -> None:
    """Publish scenario drive waypoints as a latched ``MarkerArray`` for Foxglove."""
    from geometry_msgs.msg import Point
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import ColorRGBA
    from visualization_msgs.msg import Marker, MarkerArray

    qos = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
    )
    pub = node.create_publisher(MarkerArray, "/sim/waypoints", qos)
    stamp = node.get_clock().now().to_msg()
    markers: list[Marker] = []

    if len(xs) >= 2:
        line = Marker()
        line.header.stamp = stamp
        line.header.frame_id = "map"
        line.ns = "runner_waypoints_path"
        line.id = 0
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.scale.x = 0.08
        line.color = ColorRGBA(r=1.0, g=0.45, b=0.1, a=0.8)
        line.points = [
            Point(x=float(px), y=float(py), z=0.1) for px, py in zip(xs, ys, strict=True)
        ]
        markers.append(line)

    for idx, (px, py) in enumerate(zip(xs, ys, strict=True)):
        sphere = Marker()
        sphere.header.stamp = stamp
        sphere.header.frame_id = "map"
        sphere.ns = "runner_waypoints"
        sphere.id = idx
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose.position = Point(x=float(px), y=float(py), z=0.1)
        sphere.pose.orientation.w = 1.0
        sphere.scale.x = 0.28
        sphere.scale.y = 0.28
        sphere.scale.z = 0.28
        sphere.color = ColorRGBA(r=1.0, g=0.45, b=0.1, a=0.95)
        markers.append(sphere)

    pub.publish(MarkerArray(markers=markers))


def _drive(
    node: Any,
    flight: Flight,
    pose: dict[str, float],
    content: dict[str, Any],
    tru: str,
    run: dict[str, Any],
    *,
    check_tracking: bool = False,
) -> bool:
    """Send DriveTrajectory and record whether its own result succeeded.

    The rover server admits the goal when the latch is clear and the trajectory
    is valid, then arms the rover and enables the drive. This goal passes only
    when that result is succeeded.
    """
    trajectory = content.get("trajectory") or []
    speed_mps = (
        float(trajectory[0][2])
        if trajectory and len(trajectory[0]) > 2
        else float(content.get("speed_mps", content.get("v", 1.5)))
    )
    x, y, v, course = enu_drive(pose, trajectory, speed_mps, float(content.get("distance_m", 4.0)))
    _publish_waypoints(node, x, y)
    run["stage"] = "drive"
    st0 = rover_state(tru)
    run["drive_start_sim"] = st0[0] if st0 else None
    started = flight.start_drive(x, y, v, course)
    if content.get("expect") == "reject":
        if started:
            run.setdefault("stopped_at", "drive_rejected")
        else:
            run["stage"] = "drive_rejected"
        return not started
    if not started:
        run.setdefault("stopped_at", "drive_start")
        return False
    if content.get("until") == "accept":
        return True
    wait_s = 240.0
    if trajectory:
        wps = [(float(pt[0]), float(pt[1])) for pt in trajectory]
        wait_s = max(
            240.0,
            path_length_m(wps, pose) / max(speed_mps, 0.1) + ROVER_ARM_BEFORE_DRIVE_S + 90.0,
        )
    wait_clock(
        node,
        lambda: flight.drive_done or flight.lock.losses > 0 or flight.done,
        wait_s,
    )
    if not flight.drive_done:
        flight.cancel_drive()
        if flight.lock.losses > 0:
            run.setdefault("stopped_at", "lock_lost")
        elif flight.done:
            run.setdefault("stopped_at", "follow_ended")
    st1 = rover_state(tru)
    run["drive_end_sim"] = st1[0] if st1 else None
    if flight.drive_status is not None:
        run["drive_status"] = flight.drive_status
    if not flight.drive_done or not flight.drive_succeeded():
        run.setdefault("stopped_at", "drive")
        return False
    if check_tracking:
        waypoints_ne = [(float(n), float(e)) for e, n in zip(x[1:], y[1:], strict=True)]
        if not _apply_tracking_check(tru, waypoints_ne, run):
            return False
    return True


def main() -> int:
    """Run the scenario from ``$EVADER_ORCHESTRATOR_RUN_ID`` and write ``run.json`` there."""
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    run_dir = require_run_directory()
    scenario_path = run_dir / "scenario.json"
    if not scenario_path.is_file():
        raise SystemExit(f"missing {scenario_path}")
    scenario = Scenario.from_json(json.loads(scenario_path.read_text(encoding="utf-8")))
    tru = str(run_dir / "truth.jsonl")
    run: dict[str, Any] = {"stage": "start", "spawn": scenario.pose}
    t0 = time.monotonic()
    try:
        _run_goals(scenario, tru, run)
    except Exception as exc:
        run["error"] = repr(exc)
        log.exception("follow failed")
    _attach_rtf(run, tru, t0, time.monotonic())
    return _finish(run_dir, run)


if __name__ == "__main__":
    sys.exit(main())
