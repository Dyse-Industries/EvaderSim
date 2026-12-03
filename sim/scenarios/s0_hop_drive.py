"""S0: both loops close on air_ground. The car drives under RC override with no position
estimate, then the copter hops and lands. Records outcomes; scoring is eval/s0.py.

    python3 -m scenarios.s0_hop_drive --out results/s0

A run that stops making progress is recorded as HUNG with the step it stopped in.
"""
import argparse
import sys
import time

from eval.find_car import PLACEMENTS
from eval.s0 import DRIVE_LIMIT_S, HOP_ALT_M, controls, evaluate
from harness import mav
from harness.record import load, write_json
from harness.wait import gz_world_up, tcp_up
from scenarios.find_car import spawn_car, wait_for

ROVER_ACRO, COPTER_GUIDED, COPTER_LAND = 1, 4, 9
STEER_PWM, THROTTLE_PWM = 1600, 1700   # scenario inputs: a right turn at part throttle


def last_sim_time(path):
    rows = load(path)
    return rows[-1]["sim_time"] if rows else None


def rc_override(m, steer, throttle):
    ch = [65535] * 8                    # 65535 = leave channel unchanged
    ch[0], ch[2] = steer, throttle
    m.mav.rc_channels_override_send(m.target_system, m.target_component, *ch)


def drive(rover, truth_path, log):
    log["step"] = "rover_mode"
    log["rover_mode_result"] = mav.set_mode(rover, ROVER_ACRO)   # set before arming (probe finding)
    log["step"] = "rover_arm"
    log["rover_armed"] = mav.arm(rover, True) == 0
    if not log["rover_armed"]:
        return
    log["step"] = "rover_drive"
    log["drive_start_sim_time"] = last_sim_time(truth_path)
    end = time.time() + DRIVE_LIMIT_S + 1.0
    while time.time() < end:
        rc_override(rover, STEER_PWM, THROTTLE_PWM)
        time.sleep(0.05)
    rc_override(rover, 1500, 1500)
    log["drive_end_sim_time"] = last_sim_time(truth_path)
    mav.arm(rover, False)


def hop(copter, log):
    t0 = time.time()
    log["step"] = "copter_arm"
    armed = False
    while time.time() - t0 < 300 and not armed:
        mav.set_mode(copter, COPTER_GUIDED)
        armed = mav.arm(copter, True) == 0
        if not armed:
            time.sleep(3)
    log["copter_armed"] = armed
    if not armed:
        return
    log["step"] = "copter_climb"
    mav.command(copter, 22, 0, 0, 0, 0, 0, 0, HOP_ALT_M)
    while time.time() - t0 < 300:
        g = copter.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=2)
        if g and g.relative_alt / 1000 >= HOP_ALT_M - 0.3:
            log["copter_reached_hop"] = True
            break
    log["step"] = "copter_land"
    mav.set_mode(copter, COPTER_LAND)
    while time.time() - t0 < 600:
        if mav.mode_now(copter)[1] is False:
            log["copter_landed_disarmed"] = True
            break
    log["step"] = "done"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="results/s0")
    a = ap.parse_args()
    truth_path = f"{a.out}/truth.jsonl"
    case = PLACEMENTS[0]
    log = {"case": case, "step": "gz"}
    try:
        if not wait_for(lambda: gz_world_up("air_ground"), 300):
            return finish(a.out, log, truth_path, hung=True)
        log["spawn"] = spawn_car(case)
        log["step"] = "connect"
        if not (wait_for(lambda: tcp_up("127.0.0.1", 5770), 120)):
            return finish(a.out, log, truth_path, hung=True)
        rover = mav.connect("tcp:127.0.0.1:5770")
        if not (wait_for(lambda: tcp_up("127.0.0.1", 5760), 120)):
            return finish(a.out, log, truth_path, hung=True)
        copter = mav.connect("tcp:127.0.0.1:5760")
        drive(rover, truth_path, log)
        hop(copter, log)
        rover.close(); copter.close()
    except Exception as exc:              # recorded, not hidden
        log["error"] = repr(exc)
        return finish(a.out, log, truth_path, hung=True)
    return finish(a.out, log, truth_path, hung=log["step"] != "done")


def finish(out, log, truth_path, hung):
    log["hung_at"] = log["step"] if hung else None
    res = dict(log)
    res.update(evaluate(load(truth_path), log))
    res["controls"] = controls(log)
    write_json(f"{out}/run.json", res)
    print("s0: result", res, flush=True)
    return 0 if not hung else 3


if __name__ == "__main__":
    sys.exit(main())
