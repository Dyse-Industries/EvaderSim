"""Companion link check: Gazebo /clock and both vehicles reach the ROS graph through
mavlink-router and mavros, and the UAV accepts GUIDED, arm and disarm through mavros.
Records what it observed; it applies no pass threshold.

Runs in the companion image:
    python3 -m scenarios.link_check --out results/link/run.json
"""
import argparse
import json
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State, TimesyncStatus
from mavros_msgs.srv import CommandBool, MessageInterval, SetMode
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

TIMEOUT_S = 300


def stamp_s(t):
    return t.sec + t.nanosec * 1e-9


class Check:
    def __init__(self, node):
        self.node = node
        self.last = {}
        self.count = {}
        node.create_subscription(Clock, "/clock", self._cb("clock"), 10)
        for v in ("uav", "ugv"):
            node.create_subscription(State, f"/{v}/mavros/state", self._cb(f"{v}_state"), 10)
        node.create_subscription(PoseStamped, "/uav/mavros/local_position/pose", self._cb("uav_pose"),
                                 qos_profile_sensor_data)
        node.create_subscription(TimesyncStatus, "/uav/mavros/timesync_status", self._cb("uav_timesync"),
                                 qos_profile_sensor_data)

    def _cb(self, key):
        def f(msg):
            self.last[key] = msg
            self.count[key] = self.count.get(key, 0) + 1
        return f

    def spin_until(self, pred, timeout):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if pred():
                return True
        return False

    def call(self, srv_type, name, req, timeout=10):
        cli = self.node.create_client(srv_type, name)
        if not cli.wait_for_service(timeout_sec=timeout):
            return None
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout)
        return fut.result()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node("link_check")
    c = Check(node)
    res = {}
    t0 = time.time()

    def connected(v):
        s = c.last.get(f"{v}_state")
        return bool(s and s.connected)

    res["clock"] = c.spin_until(lambda: c.count.get("clock", 0) > 10, TIMEOUT_S)
    res["uav_connected"] = c.spin_until(lambda: connected("uav"), TIMEOUT_S)
    res["ugv_connected"] = c.spin_until(lambda: connected("ugv"), TIMEOUT_S)
    if res["uav_connected"]:  # LOCAL_POSITION_NED and ATTITUDE_QUATERNION at 50 Hz
        res["uav_intervals_set"] = [bool(r and r.success) for r in (
            c.call(MessageInterval, "/uav/mavros/set_message_interval",
                   MessageInterval.Request(message_id=i, message_rate=hz)) for i, hz in ((32, 50.0), (31, 50.0)))]
    res["uav_pose"] = c.spin_until(lambda: "uav_pose" in c.last, 60)
    res["uav_timesync"] = c.spin_until(lambda: "uav_timesync" in c.last, 30)
    if res["uav_timesync"]:
        t = c.last["uav_timesync"]
        res["uav_timesync_offset_ns"] = t.estimated_offset_ns
        res["uav_timesync_rtt_ms"] = t.round_trip_time_ms
        res["uav_timesync_remote_ns"] = t.remote_timestamp_ns
        res["uav_timesync_header_s"] = stamp_s(t.header.stamp)
    if res["uav_pose"] and res["clock"]:
        c.count["uav_pose"] = 0
        c.spin_until(lambda: c.count.get("uav_pose", 0) >= 50, 30)
        res["uav_pose_stamp_minus_clock_s"] = stamp_s(c.last["uav_pose"].header.stamp) - stamp_s(c.last["clock"].clock)
        n0, s0 = c.count["uav_pose"], stamp_s(c.last["clock"].clock)
        c.spin_until(lambda: stamp_s(c.last["clock"].clock) - s0 >= 5.0, 60)
        res["uav_pose_msgs_per_clock_s"] = (c.count["uav_pose"] - n0) / max(1e-9, stamp_s(c.last["clock"].clock) - s0)
    if res["uav_connected"]:
        r = c.call(SetMode, "/uav/mavros/set_mode", SetMode.Request(custom_mode="GUIDED"))
        res["uav_guided_sent"] = bool(r and r.mode_sent)
        res["uav_guided"] = c.spin_until(lambda: c.last["uav_state"].mode == "GUIDED", 10)
        armed = False
        end = time.time() + 180
        while not armed and time.time() < end:  # arming waits for the copter EKF
            r = c.call(CommandBool, "/uav/mavros/cmd/arming", CommandBool.Request(value=True))
            armed = bool(r and r.success) and c.spin_until(lambda: c.last["uav_state"].armed, 5)
            if not armed:
                c.spin_until(lambda: False, 3)
        res["uav_armed"] = armed
        if armed:
            r = c.call(CommandBool, "/uav/mavros/cmd/arming", CommandBool.Request(value=False))
            res["uav_disarmed"] = c.spin_until(lambda: not c.last["uav_state"].armed, 10)
    res["ugv_mode"] = c.last["ugv_state"].mode if "ugv_state" in c.last else None
    res["wall_s"] = round(time.time() - t0, 1)
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, "w") as f:
        json.dump(res, f, indent=2)
    print("link_check:", json.dumps(res), flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
