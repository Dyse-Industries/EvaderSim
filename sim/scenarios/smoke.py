"""Smoke test: the two-vehicle stack comes up and closes its loops on air_ground.

The car is parked at the first find-the-car placement (2 m north). The copter arms in GUIDED and hops to HOP_ALT_M; while it holds,
the companion must report a beacon fix and the car is driven by RC override in MANUAL
(no position estimate) for DRIVE_LIMIT_S; then the copter lands. Records outcomes only;
scoring is eval/smoke.py.

    python3 -m scenarios.smoke --out results/smoke

Every step has a harness timeout. A step that runs out of time ends the run, which is
recorded as NO VERDICT with the step it stopped in.
"""
import argparse
import sys
import time

from eval.find_car import PLACEMENTS
from eval.smoke import DRIVE_LIMIT_S, HOP_ALT_M, controls, evaluate
from harness import mav
from harness.awake import AwakeClock
from harness.record import load, write_json
from harness.wait import gz_world_up, tcp_up
from scenarios.find_car import spawn_car, wait_for

ROVER_MANUAL, COPTER_GUIDED, COPTER_LAND = 0, 4, 9
STEER_PWM, THROTTLE_PWM = 1600, 1700   # scenario inputs: a right turn at part throttle
FIX_WAIT_S = 60                         # harness wait for the first fix at the hop altitude


class Hung(Exception):
    pass


def last_sim_time(path):
    rows = load(path)
    return rows[-1]["sim_time"] if rows else None


def watch_heartbeats(m, log):
    def hook(_conn, msg):
        if msg.get_type() == "HEARTBEAT" and msg.get_srcSystem() not in log["heartbeat_sysids"]:
            log["heartbeat_sysids"].append(msg.get_srcSystem())
    m.message_hooks.append(hook)


def copter_armed_now(m, timeout=3):
    """Armed flag from the copter's own heartbeat (other systems' heartbeats are routed here too)."""
    clock = AwakeClock()
    while clock.elapsed() < timeout:
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if hb and hb.get_srcSystem() == 1 and hb.get_srcComponent() == 1:
            return bool(hb.base_mode & 128)
    return None


def rc_override(m, steer, throttle):
    ch = [65535] * 8                    # 65535 = leave channel unchanged
    ch[0], ch[2] = steer, throttle
    m.mav.rc_channels_override_send(m.target_system, m.target_component, *ch)


def climb(copter, truth_path, log):
    log["step"] = "copter_arm"
    clock = AwakeClock()
    while clock.elapsed() < 300:
        mav.set_mode(copter, COPTER_GUIDED)
        if mav.arm(copter, True) == 0:
            log["copter_armed"] = True
            break
        time.sleep(3)
    else:
        raise Hung
    log["step"] = "copter_climb"
    log["climb_start_sim_time"] = last_sim_time(truth_path)
    mav.command(copter, 22, 0, 0, 0, 0, 0, 0, HOP_ALT_M)
    clock = AwakeClock()
    while clock.elapsed() < 120:
        g = copter.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=2)
        if g and g.relative_alt / 1000 > HOP_ALT_M - 0.5:
            log["copter_reached_hop"] = True
            return
    raise Hung


def wait_fix(copter, est_path, log):
    log["step"] = "first_fix"
    clock = AwakeClock()
    while clock.elapsed() < FIX_WAIT_S:
        mav.pump(copter, 1.0)
        if any("n" in r for r in load(est_path)):
            log["first_fix_wall_s"] = round(clock.elapsed(), 1)
            return


def drive(rover, truth_path, log):
    log["step"] = "rover_mode"
    log["rover_mode_result"] = mav.set_mode(rover, ROVER_MANUAL)
    log["step"] = "rover_arm"
    log["rover_armed"] = mav.arm(rover, True) == 0
    if not log["rover_armed"]:
        return
    log["step"] = "rover_drive"
    log["drive_start_sim_time"] = last_sim_time(truth_path)
    clock = AwakeClock()
    servo = []
    while clock.elapsed() < DRIVE_LIMIT_S + 1.0:
        rc_override(rover, STEER_PWM, THROTTLE_PWM)
        s = rover.recv_match(type="SERVO_OUTPUT_RAW", blocking=False)
        if s:
            servo.append([s.servo1_raw, s.servo3_raw])
        time.sleep(0.05)
    rc_override(rover, 1500, 1500)
    log["rover_servo_1_3_last"] = servo[-1] if servo else None   # diagnostic: steering, throttle out
    log["drive_end_sim_time"] = last_sim_time(truth_path)
    mav.arm(rover, False)


def land(copter, log):
    log["step"] = "copter_land"
    mav.set_mode(copter, COPTER_LAND)
    clock = AwakeClock()
    while clock.elapsed() < 300:
        if copter_armed_now(copter) is False:
            log["copter_landed_disarmed"] = True
            return
    raise Hung


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="results/smoke")
    a = ap.parse_args()
    case = PLACEMENTS[0]
    d = f"{a.out}/{case['id']}"
    truth_path, est_path = f"{d}/truth.jsonl", f"{d}/estimates.jsonl"
    log = {"case": case, "step": "gz", "heartbeat_sysids": []}
    try:
        if not wait_for(lambda: gz_world_up("air_ground"), 300):
            raise Hung
        log["gz_up"] = True
        log["spawn"] = spawn_car(case)
        log["step"] = "connect"
        if not wait_for(lambda: tcp_up("127.0.0.1", 5770), 120):
            raise Hung
        rover = mav.connect("tcp:127.0.0.1:5770")   # rover SITL boots only once its first port is connected
        watch_heartbeats(rover, log)
        log["heartbeat_sysids"].append(rover.target_system)
        if not wait_for(lambda: tcp_up("127.0.0.1", 5760), 120):
            raise Hung
        copter = mav.connect("tcp:127.0.0.1:5760")
        watch_heartbeats(copter, log)
        log["heartbeat_sysids"].append(copter.target_system)
        mav.set_interval(copter, 33, 200000)        # GLOBAL_POSITION_INT at 5 Hz
        mav.set_interval(rover, 36, 100000)         # SERVO_OUTPUT_RAW at 10 Hz (diagnostic)
        climb(copter, truth_path, log)
        wait_fix(copter, est_path, log)
        drive(rover, truth_path, log)
        land(copter, log)
        log["step"] = "done"
        rover.close(); copter.close()
    except Hung:
        pass
    except Exception as exc:              # recorded, not hidden
        log["error"] = repr(exc)
    return finish(d, log, truth_path, est_path)


def finish(d, log, truth_path, est_path):
    log["hung_at"] = None if log["step"] == "done" else log["step"]
    log["heartbeat_sysids"] = sorted(set(log["heartbeat_sysids"]))
    log["computer_asleep_s"] = round(AwakeClock.total_paused_s)
    res = dict(log)
    res.update(evaluate(load(truth_path), load(est_path), log))
    res["controls"] = controls(log)
    write_json(f"{d}/case.json", res)
    failed = [k for k, ok in res["checks"].items() if not ok]
    print(f"smoke: {res['verdicts']['smoke']}" + (f", failed checks: {', '.join(failed)}" if failed else ", every check passed")
          + f"; details in {d}/case.json", flush=True)
    return 0 if log["hung_at"] is None else 3


if __name__ == "__main__":
    sys.exit(main())
