"""Smoke and track procedures. Canonical entry: python3 -m evadersim_py.runner."""

from __future__ import annotations

import json
import logging
import os
import sys
import threading
from pathlib import Path
from typing import Any

from evadersim_py.car_driver import (
    Sticks,
    apply_drive,
    car_state,
    cohort_waypoints,
    load_rc,
    path_length_m,
)
from evadersim_py.record import write_json
from evadersim_py.ros import (
    LAND_LIMIT_S,
    Flight,
    arm_start,
    battery_param,
    close_node,
    link,
    wait_disarm,
    wait_flag,
)
from evadersim_py.runtime import boot

log = logging.getLogger(__name__)


def load_procedure(name: str) -> dict[str, Any]:
    """The named built-in procedure."""
    procedures = {
        "smoke": {"goal": "none"},
        "track": {
            "goal": "follow",
            "duration_s": 150.0,
            "altitude_m": 20.0,
            "drive": {"distance_m": 4.0, "speed_mps": 1.5, "stop_s": 1.0},
        },
    }
    if name not in procedures:
        raise SystemExit(f"unknown procedure {name!r}; expected smoke or track")
    return procedures[name]


def drive(
    proc: dict[str, Any],
    pose: dict[str, float],
    tru: str,
    flight: Flight,
    run: dict[str, Any],
    rows: list[dict[str, float]] | None = None,
    rc_path: str = "",
) -> None:
    """Drive the car after startup arm. No visibility branch."""
    drive_cfg = proc.get("drive")
    if not drive_cfg:
        return
    sticks = Sticks()
    run["step"] = "drive"
    state = car_state(tru)
    run["drive_start_sim"] = state[0] if state else None
    apply_drive(drive_cfg, pose, tru, lambda: flight.done, sticks, run, rows, rc_path)
    state = car_state(tru)
    run["drive_end_sim"] = state[0] if state else None
    sticks.stop()


def follow(
    proc: dict[str, Any],
    pose: dict[str, float],
    tru: str,
    run: dict[str, Any],
    rows: list[dict[str, float]] | None = None,
    rc_path: str = "",
) -> None:
    """Send FollowCar, drive independently, then wait for landing."""
    import rclpy
    from rclpy.executors import MultiThreadedExecutor

    rclpy.init()
    node = rclpy.create_node("sim_test")
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    flight = Flight(node)
    battery_param(node)
    arm_start(node, flight, run)
    run["step"] = "follow+drive"
    flight.send(float(proc["duration_s"]))
    drive(proc, pose, tru, flight, run, rows, rc_path)
    run["goal_accepted"] = bool(flight.accepted)
    run["goal_message"] = flight.message
    aborted = bool(run.get("no_progress") or run.get("sim_stalled") or run.get("left_area"))
    if aborted:
        reason = (run.get("no_progress") or {}).get("reason") or (
            "sim_stalled" if run.get("sim_stalled") else "left_area"
        )
        flight.cancel(f"aborted:{reason}")
        log.info(f"aborting early ({reason})")
        run["step"] = "aborted"
        # Short land wait: do not burn the full FollowCar duration when stuck.
        run["disarmed"] = wait_disarm(flight, min(60.0, float(LAND_LIMIT_S)))
        run["goal_done"] = bool(flight.done)
        run["goal_message"] = flight.message
        close_node(executor, node)
        return
    run["step"] = "wait done"
    run["goal_done"] = wait_flag(lambda: flight.done, float(proc["duration_s"]) + LAND_LIMIT_S + 30)
    run["goal_message"] = flight.message
    run["step"] = "land"
    run["disarmed"] = wait_disarm(flight, LAND_LIMIT_S)
    if run.get("goal_done") and run["disarmed"]:
        run["step"] = "done"
    close_node(executor, node)


def main() -> int:
    """Run the procedure named by TEST and write its record."""
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    name = os.environ.get("TEST", "")
    if not name:
        raise SystemExit("TEST is unset")
    proc = load_procedure(name)
    run_dir = Path(os.environ.get("RUN", f"results/{name}"))
    run_dir.mkdir(parents=True, exist_ok=True)
    pose = {
        "n": float(os.environ.get("CAR_NORTH", "3")),
        "e": float(os.environ.get("CAR_EAST", "0")),
        "yaw_deg": float(os.environ.get("CAR_HEADING", "0")),
    }
    world = os.environ.get("WORLD_NAME", "air_ground")
    rc_path = os.environ.get("RC_FILE", "")
    if rc_path and name != "track":
        raise SystemExit("smoke does not drive; an RC file is only for track")
    rows = load_rc(Path(rc_path)) if rc_path else None
    shape = os.environ.get("COHORT_SHAPE", "").strip()
    if shape:
        if name != "track":
            raise SystemExit("COHORT_SHAPE is only valid for track")
        if rc_path:
            raise SystemExit("COHORT_SHAPE and RC_FILE cannot both be set")
        size_m = float(os.environ["COHORT_SIZE_M"])
        speed_mps = float(os.environ["COHORT_SPEED_MPS"])
        seed = int(os.environ.get("COHORT_SEED", "0"))
        waypoints = cohort_waypoints(shape, size_m, pose, seed)
        drive_cfg = proc.setdefault("drive", {})
        drive_cfg["waypoints"] = waypoints
        drive_cfg["speed_mps"] = speed_mps
        drive_cfg.setdefault("stop_s", 1.0)
        length = path_length_m(waypoints, pose)
        proc["duration_s"] = max(float(proc["duration_s"]), length / max(speed_mps, 0.1) + 90.0)
        log.info(
            "shape=%s size=%.1fm speed=%.2fm/s seed=%d waypoints=%d duration_s=%.1f",
            shape,
            size_m,
            speed_mps,
            seed,
            len(waypoints),
            proc["duration_s"],
        )
    ports = boot(world, pose)
    if ports is None:
        return 3
    try:
        if proc["goal"] == "none":
            link(run_dir / "run.json")
            return 0
        tru = str(run_dir / "truth.jsonl")
        run: dict[str, Any] = {"step": "start", "spawn": pose}
        if shape:
            run["cohort"] = {
                "shape": shape,
                "size_m": float(os.environ["COHORT_SIZE_M"]),
                "speed_mps": float(os.environ["COHORT_SPEED_MPS"]),
                "seed": int(os.environ.get("COHORT_SEED", "0")),
            }
        try:
            follow(proc, pose, tru, run, rows, rc_path)
        except Exception as exc:
            run["error"] = repr(exc)
            log.exception("follow failed")
        write_json(str(run_dir / "run.json"), run)
        log.info(json.dumps(run))
        return 0 if run.get("step") == "done" else 3
    finally:
        ports.close()


if __name__ == "__main__":
    sys.exit(main())
