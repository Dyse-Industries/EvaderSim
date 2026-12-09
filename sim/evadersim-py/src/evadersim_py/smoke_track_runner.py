"""Smoke and track procedures. Canonical entry: python3 -m evadersim_py.smoke_track_runner."""

from __future__ import annotations

import json
import logging
import os
import sys
import threading
import time
from pathlib import Path
from typing import Any

from evadersim_py.harness_jsonl import rtf_from_truth, write_json
from evadersim_py.rover_driver import (
    Sticks,
    apply_drive,
    load_rc,
    path_length_m,
    path_waypoints,
    rover_state,
    wait_sim,
)
from evadersim_py.sitl_flight_helpers import (
    LAND_LIMIT_S,
    Flight,
    LockHold,
    TelemetryLogger,
    arm_start,
    battery_param,
    close_node,
    ensure_ugv_armed,
    link,
    wait_disarm,
)
from evadersim_py.sitl_world_boot import boot

log = logging.getLogger(__name__)

# Goal server arms the rover only after LOCKED; wait for /uav/rover_arm_command ARM.
ROVER_ARM_BEFORE_DRIVE_S = 120.0
STATUS_HEARTBEAT_S = 15.0
# After the drive ends, keep following this long (sim seconds), then end FollowCar and land.
# Waiting out the whole FollowCar duration left ~250 s of hover over a parked, creeping rover.
POST_PATH_HOLD_S = 20.0
# Paths that brake to a stop at every waypoint (stop-and-go).
STOP_AND_GO_SHAPES = frozenset({"asterisk"})
# RoverArmCommand.msg
_ROVER_ARM = 2


def _attach_rtf(run: dict[str, Any], tru: str, t_wall_start: float, t_wall_end: float) -> None:
    """Record RTF from truth.jsonl; mark rtf_fail when below MIN_EXPECTED_RTF."""
    try:
        stats = rtf_from_truth(tru, t_wall_start, t_wall_end)
    except ValueError as exc:
        run["rtf_error"] = str(exc)
        log.warning("rtf: %s", exc)
        return
    run["rtf"] = round(stats["rtf"], 3)
    run["sim_span_s"] = round(stats["sim_span_s"], 3)
    run["wall_span_s"] = round(stats["wall_span_s"], 3)
    log.info(
        "rtf=%.3f sim_span=%.1fs wall_span=%.1fs",
        stats["rtf"],
        stats["sim_span_s"],
        stats["wall_span_s"],
    )
    raw = os.environ.get("MIN_EXPECTED_RTF", "").strip()
    if not raw:
        return
    min_rtf = float(raw)
    run["min_expected_rtf"] = min_rtf
    if stats["rtf"] < min_rtf:
        run["rtf_fail"] = True
        log.error(
            "Sim too slow: RTF=%.2f (expected >= %.2f)",
            stats["rtf"],
            min_rtf,
        )


def load_procedure(name: str) -> dict[str, Any]:
    """The named built-in procedure."""
    procedures = {
        "smoke": {"goal": "none"},
        "track": {
            "goal": "follow",
            "duration_s": 240.0,
            "altitude_m": 20.0,
            "drive": {"distance_m": 4.0, "speed_mps": 1.5, "stop_s": 1.0},
        },
    }
    if name not in procedures:
        raise SystemExit(f"unknown procedure {name!r}; expected smoke or track")
    return procedures[name]


def drive(  # noqa: PLR0913
    proc: dict[str, Any],
    pose: dict[str, float],
    tru: str,
    flight: Flight,
    run: dict[str, Any],
    rows: list[dict[str, float]] | None = None,
    rc_path: str = "",
    *,
    sticks: Sticks | None = None,
    allow: Any | None = None,
) -> None:
    """Drive the car while FollowCar may ARM the rover. No visibility branch."""
    drive_cfg = proc.get("drive")
    if not drive_cfg:
        return
    own_sticks = sticks is None
    if own_sticks:
        sticks = Sticks()
    run["step"] = "drive"
    state = rover_state(tru)
    run["drive_start_sim"] = state[0] if state else None
    apply_drive(
        drive_cfg,
        pose,
        tru,
        lambda: flight.done,
        sticks,
        run,
        rows,
        rc_path,
        allow=allow,
    )
    state = rover_state(tru)
    run["drive_end_sim"] = state[0] if state else None
    if own_sticks:
        sticks.stop()


def follow(  # noqa: PLR0915
    proc: dict[str, Any],
    pose: dict[str, float],
    tru: str,
    run: dict[str, Any],
    rows: list[dict[str, float]] | None = None,
    rc_path: str = "",
) -> None:
    """Send FollowCar, drive when the goal server ARMs the rover, then wait for landing."""
    import rclpy
    from mavros_msgs.msg import ExtendedState, State
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

    from evader_interfaces.msg import RoverArmCommand, TrackStatus

    rclpy.init()
    node = rclpy.create_node("sim_test")
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    flight = Flight(node)
    lock = LockHold()
    telemetry = TelemetryLogger(log)
    rover_arm = {"command": RoverArmCommand.RELEASE}

    def _on_track_status(msg: TrackStatus) -> None:
        lock.on_state(msg.state)
        telemetry.on_track_status(
            msg.state,
            getattr(msg, "height_above_beacon_m", None),
            lock.losses,
        )

    node.create_subscription(TrackStatus, "/ugv/track_status", _on_track_status, 10)

    def _on_uav_state(msg: Any) -> None:
        # Once the quad leaves GUIDED (LAND/RTL/…), sight is out of scope.
        mode = str(getattr(msg, "mode", "") or "").upper()
        telemetry.on_uav_state(bool(getattr(msg, "armed", False)), mode)
        if lock.acquired and mode and mode != "GUIDED":
            lock.freeze()

    def _on_extended_state(msg: ExtendedState) -> None:
        telemetry.on_extended_state(int(msg.landed_state))

    def _on_rover_arm(msg: RoverArmCommand) -> None:
        cmd = int(msg.command)
        rover_arm["command"] = cmd
        telemetry.on_rover_arm(cmd)

    latch = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    node.create_subscription(State, "/uav/mavros/state", _on_uav_state, 10)
    node.create_subscription(ExtendedState, "/uav/mavros/extended_state", _on_extended_state, 10)
    node.create_subscription(RoverArmCommand, "/uav/rover_arm_command", _on_rover_arm, latch)

    stop_heartbeat = threading.Event()

    def _heartbeat() -> None:
        while not stop_heartbeat.wait(STATUS_HEARTBEAT_S):
            log.info(telemetry.status_line(str(run.get("step", "unknown"))))

    threading.Thread(target=_heartbeat, daemon=True).start()
    try:
        battery_param(node)
        arm_start(node, flight, run)
        run["step"] = "follow+drive"
        # Tests leave mission:=none at launch; start FollowCar through the mission client.
        flight.send(float(proc["duration_s"]))
        run["goal_accepted"] = bool(flight.accepted)
        run["goal_message"] = flight.message
        sticks = Sticks()
        log.info("waiting for FOLLOW + LOCKED before drive (%.0fs sim)", ROVER_ARM_BEFORE_DRIVE_S)
        wait_sim(
            tru,
            ROVER_ARM_BEFORE_DRIVE_S,
            stop=lambda: flight.goal_phase == "FOLLOW" and lock.acquired,
            run=run,
        )
        ready_to_arm = flight.goal_phase == "FOLLOW" and lock.acquired
        run["rover_arm_before_drive"] = ready_to_arm and ensure_ugv_armed(
            node, flight, run, armed_key="ugv_armed", sent_key="ugv_arm_sent"
        )
        if not run["rover_arm_before_drive"]:
            run["no_progress"] = {
                "reason": "no_rover_arm_before_drive",
                "wait_s": ROVER_ARM_BEFORE_DRIVE_S,
                "rover_arm_command": rover_arm["command"],
            }
            log.error("FOLLOW+LOCKED or UGV arm failed before drive")
            sticks.stop()
        else:
            drive(
                proc,
                pose,
                tru,
                flight,
                run,
                rows,
                rc_path,
                sticks=sticks,
                allow=lambda: True,
            )
            sticks.stop()
        aborted = bool(run.get("no_progress") or run.get("sim_stalled") or run.get("left_area"))
        if aborted:
            reason = (run.get("no_progress") or {}).get("reason") or (
                "sim_stalled" if run.get("sim_stalled") else "left_area"
            )
            flight.cancel(f"aborted:{reason}")
            log.info(f"aborting early ({reason})")
            run["step"] = "aborted"
            lock.freeze()
            # Short land wait: do not burn the full FollowCar duration when stuck.
            run["disarmed"] = wait_disarm(flight, min(60.0, float(LAND_LIMIT_S)))
            run["goal_done"] = bool(flight.done)
            run["goal_message"] = flight.message
            _record_lock(run, lock)
            return
        # Follow the stopped rover for POST_PATH_HOLD_S, then end the case. FollowCar's
        # duration is only an upper bound; the case does not wait it out.
        run["step"] = "hold"
        run["post_path_hold_s"] = POST_PATH_HOLD_S
        wait_sim(tru, POST_PATH_HOLD_S, stop=lambda: flight.done, run=run)
        run["goal_ended_before_hold"] = bool(flight.done)
        run["goal_done"] = "sim_stalled" not in run
        run["goal_message"] = flight.message
        # FollowCar completes into HOVER; freeze lock scoring and command LAND explicitly.
        lock.freeze()
        run["step"] = "land"
        if not flight.done:
            flight.cancel("track_done")
        run["disarmed"] = wait_disarm(flight, LAND_LIMIT_S)
        if run.get("goal_done") and run["disarmed"]:
            run["step"] = "done"
        _record_lock(run, lock)
    finally:
        stop_heartbeat.set()
        close_node(executor, node)


def _record_lock(run: dict[str, Any], lock: LockHold) -> None:
    """Write lock-hold fields; mark lock_fail when the track did not hold lock."""
    run.update(lock.snapshot())
    if lock.ok:
        return
    run["lock_fail"] = True
    if not lock.acquired:
        log.error("lock hold failed: never acquired LOCKED on /ugv/track_status")
    else:
        log.error("lock hold failed: %d LOCKED→LOST after first lock", lock.losses)


def _status_code(run: dict[str, Any]) -> int:
    """Logical procedure outcome: 0 done, 3 unfinished / RTF / lock warning."""
    if run.get("rtf_fail") or run.get("lock_fail"):
        return 3
    return 0 if run.get("step") == "done" else 3


def _finish(run_dir: Path, run: dict[str, Any]) -> int:
    """Write ``run.json``, log the logical status, always exit 0 for compose."""
    code = _status_code(run)
    run["status_code"] = code
    if code != 0 and "stopped_at" not in run and run.get("step") not in (None, "done"):
        run["stopped_at"] = run["step"]
    write_json(str(run_dir / "run.json"), run)
    log.info(json.dumps(run))
    if code == 0:
        log.info("test: done (status_code=0)")
    else:
        log.error(
            "test: procedure warning (status_code=%s stopped_at=%s); see run.json",
            code,
            run.get("stopped_at", run.get("step")),
        )
    return 0


def main() -> int:
    """Run the procedure named by TEST and write its record.

    Procedure outcomes (timeout, RTF, lock) are recorded in ``run.json`` as
    ``status_code`` and logged. The process always exits 0 so compose does not
    treat a soft procedure warning as a container failure.
    """
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    name = os.environ.get("TEST", "")
    if not name:
        raise SystemExit("TEST is unset")
    proc = load_procedure(name)
    run_dir = Path(os.environ.get("RUN", f"results/{name}"))
    run_dir.mkdir(parents=True, exist_ok=True)
    pose = {
        "n": float(os.environ.get("ROVER_NORTH", "3")),
        "e": float(os.environ.get("ROVER_EAST", "0")),
        "yaw_deg": float(os.environ.get("ROVER_HEADING", "0")),
    }
    world = os.environ.get("WORLD_NAME", "air_ground")
    rc_path = os.environ.get("RC_FILE", "")
    if rc_path and name != "track":
        raise SystemExit("smoke does not drive; an RC file is only for track")
    rows = load_rc(Path(rc_path)) if rc_path else None
    shape = os.environ.get("SWEEP_SHAPE", "").strip()
    if shape:
        if name != "track":
            raise SystemExit("SWEEP_SHAPE is only valid for track")
        if rc_path:
            raise SystemExit("SWEEP_SHAPE and RC_FILE cannot both be set")
        size_m = float(os.environ["SWEEP_SIZE_M"])
        speed_mps = float(os.environ["SWEEP_SPEED_MPS"])
        seed = int(os.environ.get("SWEEP_SEED", "0"))
        waypoints = path_waypoints(shape, size_m, pose, seed)
        drive_cfg = proc.setdefault("drive", {})
        drive_cfg["waypoints"] = waypoints
        drive_cfg["speed_mps"] = speed_mps
        drive_cfg["stop_at_waypoints"] = shape in STOP_AND_GO_SHAPES
        drive_cfg.setdefault("stop_s", 1.0)
        length = path_length_m(waypoints, pose)
        proc["duration_s"] = max(
            float(proc["duration_s"]),
            length / max(speed_mps, 0.1) + ROVER_ARM_BEFORE_DRIVE_S + 90.0,
        )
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
        return _finish(
            run_dir,
            {"step": "boot_failed", "stopped_at": "boot", "spawn": pose},
        )
    try:
        if proc["goal"] == "none":
            link(run_dir / "run.json")
            return 0
        tru = str(run_dir / "truth.jsonl")
        run: dict[str, Any] = {"step": "start", "spawn": pose}
        if shape:
            run["path"] = {
                "shape": shape,
                "size_m": float(os.environ["SWEEP_SIZE_M"]),
                "speed_mps": float(os.environ["SWEEP_SPEED_MPS"]),
                "seed": int(os.environ.get("SWEEP_SEED", "0")),
            }
        t_wall_start = time.monotonic()
        try:
            follow(proc, pose, tru, run, rows, rc_path)
        except Exception as exc:
            run["error"] = repr(exc)
            log.exception("follow failed")
        t_wall_end = time.monotonic()
        _attach_rtf(run, tru, t_wall_start, t_wall_end)
        env_manifest_path = run_dir / "env_manifest.json"
        if env_manifest_path.is_file():
            run["env_manifest"] = env_manifest_path.name
        return _finish(run_dir, run)
    finally:
        ports.close()


if __name__ == "__main__":
    sys.exit(main())
