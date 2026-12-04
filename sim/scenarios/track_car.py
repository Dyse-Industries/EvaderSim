"""Track a moving car with the ROS companion, one route. The goal server holds the quad at
20 m over the launch point (goal sent by the track-operator service); this scenario arms the
car with the sticks and drives it along a declared route through the car's SITL RC receiver
port, the input path of the drive session (never RC override). Scored with eval/track_car.py,
which reports errors and gaps and has no pass line.

    python3 -m scenarios.track_car --case square_slow --out results/track-car

The driver steers from Gazebo ground truth, standing in for a person watching the car; the
estimate under test never reaches the driver. Every step has a harness timeout; a step that
runs out of time is recorded with the step it stopped in.
"""
import argparse
import collections
import math
import os
import socket
import sys
import threading
import time

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

from eval.track_car import HOVER_ALT_M, ROUTES, SETTLE_S, controls, evaluate, mission
from harness import mav
from harness.frames import enu_pose_to_ned
from harness.record import load, write_json
from harness.wait import gz_world_up, tcp_up
from rc_input.channel_map import CHANNEL_COUNT, PWM_UNSET, axis_to_pwm, rc_packet
from harness.world import spawn_car, wait_for

CAR_RC = ("127.0.0.1", 5511)       # rc_input/maps/car.toml sitl_rc_port
STEER_CH, THROTTLE_CH, MODE_CH, MODE_POS1 = 1, 3, 8, 1165   # car.toml; switch position 1 selects MODE1
AREA_RADIUS_M = 5.5    # driver stops the car beyond this from the launch point (bore view edge is 7.2 m)
ARRIVE_M = 1.0         # waypoint reached; the car coasts about 0.5-1 m after throttle is cut
STEER_GAIN = 1.5       # steering stick per radian of bearing error
SPEED_KP, SPEED_KI, THROTTLE_MAX = 0.3, 0.3, 0.8   # throttle stick from speed error (stick units per m/s)
ALT_LIMIT_S, ARM_LIMIT_S, LEG_LIMIT_S = 600, 30, 60   # harness timeouts (wall seconds), not criteria


class CarTruth:
    """Latest Gazebo truth of the car (local NED) and its speed, from the world pose topic."""

    def __init__(self, world):
        self.lock = threading.Lock()
        self.hist = collections.deque(maxlen=5000)
        self.node = Node()
        self.node.subscribe(Pose_V, f"/world/{world}/pose/info", self.on_pose)

    def on_pose(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        for p in msg.pose:
            if p.name == "car":
                with self.lock:
                    if not self.hist or t > self.hist[-1][0]:
                        self.hist.append((t, enu_pose_to_ned(p.position, p.orientation)))

    def state(self):
        """(sim time, car pose, speed m/s over the last 0.1 s) or None."""
        with self.lock:
            if len(self.hist) < 2:
                return None
            t, c = self.hist[-1]
            for t_old, c_old in reversed(self.hist):
                if t - t_old >= 0.1:
                    break
        dt = t - t_old
        v = math.hypot(c["n"] - c_old["n"], c["e"] - c_old["e"]) / dt if dt > 0 else 0.0
        return t, c, v


class CarSticks:
    """Sends the car's RC receiver packet at 50 Hz: steering, throttle (0 = stop) and mode position 1."""

    def __init__(self):
        self.steer, self.throttle = 0.0, 0.0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.running = True
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while self.running:
            pwm = [PWM_UNSET] * CHANNEL_COUNT
            pwm[STEER_CH - 1] = axis_to_pwm(self.steer)
            pwm[THROTTLE_CH - 1] = axis_to_pwm(self.throttle)
            pwm[MODE_CH - 1] = MODE_POS1
            self.sock.sendto(rc_packet(pwm), CAR_RC)
            time.sleep(0.02)

    def set(self, steer, throttle):
        self.steer, self.throttle = steer, throttle


class Links:
    """GCS heartbeats to both autopilots; drains them and keeps the state the scenario needs."""

    def __init__(self, copter, rover):
        self.copter, self.rover = copter, rover
        self.last_hb = 0.0
        self.alt = None
        self.car_armed, self.car_mode = None, None

    def poll(self):
        if time.time() - self.last_hb > 1.0:
            self.copter.mav.heartbeat_send(6, 8, 0, 0, 0)
            self.rover.mav.heartbeat_send(6, 8, 0, 0, 0)
            self.last_hb = time.time()
        while (m := self.copter.recv_match(blocking=False)) is not None:
            if m.get_type() == "GLOBAL_POSITION_INT":
                self.alt = m.relative_alt / 1000
        while (m := self.rover.recv_match(blocking=False)) is not None:
            if m.get_type() == "HEARTBEAT" and m.get_srcSystem() == self.rover.target_system \
                    and m.get_srcComponent() == 1:
                self.car_armed, self.car_mode = bool(m.base_mode & 128), m.custom_mode
            elif m.get_type() == "STATUSTEXT":
                print(f"scenario: car says: {m.text}", flush=True)


def wait_sim(links, truth, seconds):
    t_end = None
    while True:
        links.poll()
        s = truth.state()
        if s:
            t_end = t_end or s[0] + seconds
            if s[0] >= t_end:
                return
        time.sleep(0.05)


def drive_leg(links, truth, sticks, target, speed, log):
    """Steer to one waypoint from truth; returns True on arrival, False if stopped early."""
    integ, t_prev = 0.0, None
    end = time.time() + LEG_LIMIT_S
    while time.time() < end:
        links.poll()
        s = truth.state()
        if s is None:
            time.sleep(0.02)
            continue
        t, c, v = s
        if math.hypot(c["n"], c["e"]) > AREA_RADIUS_M:
            log["left_area"] = {"sim_time": t, "n": c["n"], "e": c["e"]}
            return False
        dn, de = target[0] - c["n"], target[1] - c["e"]
        if math.hypot(dn, de) < ARRIVE_M:
            return True
        err = math.atan2(math.sin(math.atan2(de, dn) - c["yaw_ned"]), math.cos(math.atan2(de, dn) - c["yaw_ned"]))
        v_target = speed * max(0.3, math.cos(err))      # slow down while turning toward the waypoint
        dt = 0.0 if t_prev is None else t - t_prev
        t_prev = t
        integ = min(max(integ + (v_target - v) * dt, 0.0), THROTTLE_MAX / SPEED_KI)
        throttle = min(max(SPEED_KP * (v_target - v) + SPEED_KI * integ, 0.0), THROTTLE_MAX)
        sticks.set(max(-1.0, min(1.0, STEER_GAIN * err)), throttle)
        time.sleep(0.02)
    log["leg_timeout"] = {"target": target}
    return False


def run(route, est, tru, log):
    log["step"] = "gz"
    if not wait_for(lambda: gz_world_up("air_ground"), 300):
        return
    start = dict(route["start"], id=route["id"])
    log["spawn"] = spawn_car(start)
    print("scenario: spawn reply", log["spawn"] or "<none>", flush=True)
    log["step"] = "connect"
    if not wait_for(lambda: tcp_up("127.0.0.1", 5770), 120):
        return
    rover = mav.connect("tcp:127.0.0.1:5770")   # each SITL boots only once SERIAL0 is connected
    if not wait_for(lambda: tcp_up("127.0.0.1", 5760), 120):
        return
    copter = mav.connect("tcp:127.0.0.1:5760")
    mav.set_interval(copter, 33, 200000)
    links, truth, sticks = Links(copter, rover), CarTruth("air_ground"), CarSticks()
    print("scenario: rover and copter connected, waiting for the quad to reach height", flush=True)

    log["step"] = "climb"
    end = time.time() + ALT_LIMIT_S
    while not (links.alt and links.alt > HOVER_ALT_M - 0.5):
        if time.time() > end:
            return
        links.poll()
        time.sleep(0.05)
    log["reached_alt"] = True
    log["alt_sim_time"] = truth.state()[0] if truth.state() else None
    print(f"scenario: quad at {links.alt:.1f} m", flush=True)
    wait_sim(links, truth, SETTLE_S)

    log["step"] = "arm car"
    log["car_mode"] = links.car_mode
    sticks.set(1.0, 0.0)                          # throttle at zero, steering full right
    end = time.time() + ARM_LIMIT_S
    while not links.car_armed and time.time() < end:
        links.poll()
        time.sleep(0.05)
    sticks.set(0.0, 0.0)
    if not links.car_armed:
        return
    log["car_armed"] = True
    log["car_mode"] = links.car_mode
    print(f"scenario: car armed (mode {links.car_mode})", flush=True)
    wait_sim(links, truth, 1.0)

    log["step"] = "drive"
    log["drive_start_sim"] = truth.state()[0]
    log["legs"] = []
    for wp in route["waypoints"]:
        ok = drive_leg(links, truth, sticks, wp, route["speed_mps"], log)
        sticks.set(0.0, 0.0)
        s = truth.state()
        log["legs"].append({"target": wp, "arrived": ok, "sim_time": s[0], "speed_at_end_mps": round(s[2], 3)})
        print(f"scenario: leg to {wp}: {'arrived' if ok else 'stopped'} at sim {s[0]:.1f}", flush=True)
        if not ok:
            break
        wait_sim(links, truth, route["stop_s"])
    else:
        log["route_complete"] = True
    log["drive_end_sim"] = truth.state()[0]
    log["step"] = "done" if log.get("route_complete") else log["step"]
    sticks.set(0.0, 0.0)
    time.sleep(1.0)
    sticks.running = False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", required=True, choices=[r["id"] for r in ROUTES])
    ap.add_argument("--out", default="results/track-car")
    ap.add_argument("--flown-by", default="companion goal server (hold at 20 m over the launch point)")
    a = ap.parse_args()
    route = next(r for r in ROUTES if r["id"] == a.case)
    d = f"{a.out}/{route['id']}"
    est, tru = f"{d}/estimates.jsonl", f"{d}/truth.jsonl"
    log = {"step": "start", "spawn": None}
    try:
        run(route, est, tru, log)
    except Exception as exc:              # recorded, not hidden
        log["error"] = repr(exc)
    stopped_at = None if log["step"] == "done" else log["step"]
    estimates, truth = load(est), load(tru)
    res = {"case": route, "stopped_at": stopped_at, "n_records_logged": len(estimates),
           "flown_by": a.flown_by,
           "driven_by": "scenarios.track_car.py over the car's SITL RC receiver port, steering from truth",
           "estimated_by": "ROS nodes beacon_detector and ugv_estimator, recorded by harness/ros_estimates.py",
           "log": log, "mission": mission(log), "metrics": evaluate(estimates, truth, log),
           "controls": controls(truth, log),
           "verdicts": {"mission": mission(log)["verdict"],
                        "accuracy": "OPEN (no pass line: car motion is not in the sizing budget)"}}
    write_json(f"{d}/case.json", res)
    print("scenario: result", res, flush=True)
    sys.stdout.flush()
    os._exit(3 if stopped_at else 0)      # gz transport threads would keep the process alive


if __name__ == "__main__":
    main()
