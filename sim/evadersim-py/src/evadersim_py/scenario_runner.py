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

from evadersim_py.gz.startup import boot
from evadersim_py.mock_operator import (
    Sticks,
    apply_drive,
    load_rc,
    path_length_m,
    path_waypoints,
    rover_state,
    wait_sim,
)
from evadersim_py.ros_flight import (
    LAND_LIMIT_S,
    Flight,
    arm_start,
    battery_param,
    close_node,
    ensure_ugv_armed,
    link,
    set_battery,
    wait_disarm,
    wait_flag,
)

log = logging.getLogger(__name__)

ROVER_ARM_BEFORE_DRIVE_S = 120.0
POST_PATH_HOLD_S = 20.0
STOP_AND_GO_SHAPES = frozenset({"asterisk"})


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
    if run.get("rtf_fail") or run.get("lock_fail"):
        return 3
    if "disarmed" in run and not run["disarmed"]:
        return 3
    return 0 if run.get("step") == "done" else 3


def _finish(run_dir: Path, run: dict[str, Any]) -> int:
    code = _status_code(run)
    run["status_code"] = code
    if code != 0 and "stopped_at" not in run and run.get("step") not in (None, "done"):
        run["stopped_at"] = run["step"]
    out = run_dir / "run.json"
    out.write_text(json.dumps(run, indent=2) + "\n", encoding="utf-8")
    log.info(json.dumps(run))
    return 0


def _run_follow(
    scenario: dict[str, Any],
    drive_cfg: dict[str, Any],
    tru: str,
    run: dict[str, Any],
    rows: list[dict[str, float]] | None,
    rc_path: str,
) -> None:
    import rclpy
    from rclpy.executors import MultiThreadedExecutor

    rclpy.init()
    node = rclpy.create_node("scenario_runner")
    duration_s = float(drive_cfg.get("duration_s", 240.0))
    flight = Flight(node, duration_s=duration_s)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        set_battery(node, battery_param())
        run["step"] = "follow_start"
        if not flight.start():
            run["stopped_at"] = "follow_start"
            return
        run["step"] = "arm_wait"
        if not arm_start(flight):
            run["stopped_at"] = "arm_wait"
            return
        ensure_ugv_armed(node, flight)
        run["step"] = "lock_wait"
        wait_flag(lambda: flight.lock.acquired or flight.done, 60.0)
        sticks = Sticks()
        try:
            run["step"] = "drive"
            st0 = rover_state(tru)
            run["drive_start_sim"] = st0[0] if st0 else None
            apply_drive(
                drive_cfg, scenario["pose"], tru, lambda: flight.done, sticks, run, rows, rc_path
            )
            st1 = rover_state(tru)
            run["drive_end_sim"] = st1[0] if st1 else None
            wait_sim(tru, POST_PATH_HOLD_S, lambda: flight.done)
        finally:
            sticks.stop()
        run["step"] = "land"
        flight.cancel_and_land()
        run["disarmed"] = wait_disarm(flight, LAND_LIMIT_S)
        run.update(flight.lock.snapshot())
        if not flight.lock.ok:
            run["lock_fail"] = True
        run["step"] = "done"
    finally:
        close_node(executor, node)
        rclpy.try_shutdown()


def main() -> int:
    """Run the scenario from ``$RUN/scenario.json`` and write ``$RUN/run.json``."""
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    run_dir = Path(os.environ.get("RUN", f"results/{os.environ.get('TEST', 'track')}"))
    run_dir.mkdir(parents=True, exist_ok=True)
    scenario_path = run_dir / "scenario.json"
    if not scenario_path.is_file():
        raise SystemExit(f"missing {scenario_path}")
    scenario = json.loads(scenario_path.read_text(encoding="utf-8"))
    pose = scenario["pose"]
    world = scenario["world_name"]

    drive_cfg: dict[str, Any] = {
        "distance_m": 4.0,
        "speed_mps": 1.5,
        "stop_s": 1.0,
        "duration_s": 240.0,
    }
    rc_path = ""
    rows: list[dict[str, float]] | None = None
    for step in scenario.get("steps", ()):
        kind, params = step["kind"], step.get("params", {})
        if kind == "drive_rc":
            rc_path = str(params["rc_file"])
            rows = load_rc(Path(rc_path))
        elif kind == "drive_path":
            shape = str(params["shape"])
            size_m, speed_mps, seed = (
                float(params["size_m"]),
                float(params["speed_mps"]),
                int(params.get("seed", 0)),
            )
            wps = path_waypoints(shape, size_m, pose, seed)
            drive_cfg.update(
                waypoints=wps,
                speed_mps=speed_mps,
                stop_at_waypoints=shape in STOP_AND_GO_SHAPES,
                duration_s=max(
                    240.0,
                    path_length_m(wps, pose) / max(speed_mps, 0.1)
                    + ROVER_ARM_BEFORE_DRIVE_S
                    + 90.0,
                ),
            )

    ports = boot(world)
    if ports is None:
        return _finish(run_dir, {"step": "boot_failed", "stopped_at": "boot", "spawn": pose})
    try:
        if scenario["name"] == "smoke":
            link(run_dir / "run.json")
            return 0
        tru = str(run_dir / "truth.jsonl")
        run: dict[str, Any] = {"step": "start", "spawn": pose}
        t0 = time.monotonic()
        try:
            _run_follow(scenario, drive_cfg, tru, run, rows, rc_path)
        except Exception as exc:
            run["error"] = repr(exc)
            log.exception("follow failed")
        _attach_rtf(run, tru, t0, time.monotonic())
        return _finish(run_dir, run)
    finally:
        ports.close()


if __name__ == "__main__":
    sys.exit(main())
