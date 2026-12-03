"""Companion process for simulation.

Reads the downward camera over Gazebo transport and the quad's attitude and local
position over MAVLink, estimates the car position with beacon.py and writes one JSON
line per image (with the fix when there is one).

The companion clock is the Gazebo clock, the clock that stamps the images. TIMESYNC
with the flight controller maps that clock to the flight controller's boot time, and
attitude and position are interpolated at each image's stamp.
"""
import argparse
import bisect
import json
import math
import threading
import time

import numpy as np
from gz.msgs10.camera_info_pb2 import CameraInfo
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node
from pymavlink import mavutil

import beacon


class Clock_:
    """Latest Gazebo clock reading, in nanoseconds."""
    def __init__(self):
        self.ns = None

    def on_clock(self, msg):
        self.ns = msg.sim.sec * 1_000_000_000 + msg.sim.nsec


class QuadState:
    BUFFER = 250            # samples kept per stream (5 s at 50 Hz)

    def __init__(self, url, clock):
        self.lock = threading.Lock()
        self.clock = clock
        self.att = []       # (time_boot_ms, roll, pitch, yaw)
        self.ned = []       # (time_boot_ms, x, y, z)
        self.offset_ns = None   # flight-controller boot time minus Gazebo time
        self.best_rtt_ns = None
        self.m = mavutil.mavlink_connection(url, source_system=191)
        self.m.wait_heartbeat(timeout=120)
        for msgid in (30, 32):  # ATTITUDE, LOCAL_POSITION_NED at 50 Hz
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                         511, 0, msgid, 20000, 0, 0, 0, 0, 0)
        threading.Thread(target=self._run, daemon=True).start()
        threading.Thread(target=self._tick, daemon=True).start()

    def _tick(self):
        """1 Hz heartbeat and TIMESYNC request."""
        while True:
            self.m.mav.heartbeat_send(18, 8, 0, 0, 4)   # ONBOARD_CONTROLLER, AUTOPILOT_INVALID, ACTIVE
            if self.clock.ns is not None:
                self.m.mav.timesync_send(0, self.clock.ns)
            time.sleep(1.0)

    def _run(self):
        while True:
            msg = self.m.recv_match(type=["ATTITUDE", "LOCAL_POSITION_NED", "TIMESYNC"], blocking=True, timeout=1)
            if msg is None:
                continue
            with self.lock:
                kind = msg.get_type()
                if kind == "ATTITUDE":
                    self._push(self.att, (msg.time_boot_ms, msg.roll, msg.pitch, msg.yaw))
                elif kind == "LOCAL_POSITION_NED":
                    self._push(self.ned, (msg.time_boot_ms, msg.x, msg.y, msg.z))
                elif msg.tc1 != 0 and self.clock.ns is not None:
                    # Reply to our request: tc1 is the controller's receive time, ts1 our send time.
                    now = self.clock.ns
                    rtt = now - msg.ts1
                    if rtt >= 0 and (self.best_rtt_ns is None or rtt <= self.best_rtt_ns):
                        self.best_rtt_ns = rtt
                        self.offset_ns = msg.tc1 - (msg.ts1 + now) // 2

    def _push(self, buf, sample):
        if buf and sample[0] < buf[-1][0]:
            buf.clear()     # controller rebooted
        buf.append(sample)
        del buf[:-self.BUFFER]

    @staticmethod
    def _interp(buf, t_ms, angles=False):
        times = [s[0] for s in buf]
        i = bisect.bisect_left(times, t_ms)
        if i == 0 or i == len(buf):
            return None
        (t0, *a), (t1, *b) = buf[i - 1], buf[i]
        w = (t_ms - t0) / (t1 - t0) if t1 > t0 else 0.0
        out = []
        for x, y in zip(a, b):
            d = math.atan2(math.sin(y - x), math.cos(y - x)) if angles else y - x
            v = x + w * d
            out.append(math.atan2(math.sin(v), math.cos(v)) if angles else v)
        return tuple(out)

    def at(self, stamp_ns):
        """Attitude and position at a Gazebo-clock stamp: (att, ned), "wait" while the
        streams have not yet passed the stamp, or None when it cannot be paired."""
        with self.lock:
            if self.offset_ns is None or not self.att or not self.ned:
                return None
            t_ms = (stamp_ns + self.offset_ns) / 1e6
            if t_ms >= self.att[-1][0] or t_ms >= self.ned[-1][0]:
                return "wait"
            att, ned = self._interp(self.att, t_ms, angles=True), self._interp(self.ned, t_ms)
            return (att, ned) if att and ned else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mav", default="tcp:127.0.0.1:5762")
    ap.add_argument("--image-topic", default="/downcam/image")
    ap.add_argument("--info-topic", default="/downcam/camera_info")
    ap.add_argument("--clock-topic", default="/clock")
    ap.add_argument("--pair-wait-s", type=float, default=0.2,
                    help="wall seconds to wait for attitude past an image stamp")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    clock = Clock_()
    clk_node = Node()
    clk_node.subscribe(Clock, args.clock_topic, clock.on_clock)
    quad = QuadState(args.mav, clock)
    latest = {"img": None, "K": None}
    cond = threading.Condition()

    def on_info(msg):
        latest["K"] = np.array(msg.intrinsics.k, dtype=np.float64).reshape(3, 3)

    def on_image(msg):
        with cond:
            latest["img"] = msg
            cond.notify()

    node = Node()
    node.subscribe(CameraInfo, args.info_topic, on_info)
    node.subscribe(Image, args.image_topic, on_image)

    stats = {"images": 0, "fixes": 0, "unpaired": 0, "last": None, "t": time.time()}
    print(f"companion: writing {args.out}", flush=True)
    with open(args.out, "a") as f:
        while True:
            if time.time() - stats["t"] >= 2.0:
                print(f"companion: images={stats['images']} fixes={stats['fixes']} unpaired={stats['unpaired']} "
                      f"timesync_rtt_ms={None if quad.best_rtt_ns is None else quad.best_rtt_ns / 1e6} "
                      f"last={stats['last']}", flush=True)
                stats["t"] = time.time()
            with cond:
                cond.wait(timeout=1.0)
                msg, latest["img"] = latest["img"], None
            if msg is None or latest["K"] is None:
                continue
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nsec
            pair, deadline = quad.at(stamp_ns), time.time() + args.pair_wait_s
            while pair == "wait" and time.time() < deadline:
                time.sleep(0.005)
                pair = quad.at(stamp_ns)
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width)
            pts = beacon.detect_leds(img)
            rec = {"sim_time": round(stamp_ns * 1e-9, 4), "n_blobs": int(len(pts))}
            if pair in (None, "wait"):
                stats["unpaired"] += 1
                rec["unpaired"] = True
            att, ned = pair if pair not in (None, "wait") else (None, None)
            sol = beacon.solve_beacon(pts, latest["K"]) if att else None
            if sol is not None:
                R, t, err = sol
                pos, heading = beacon.car_in_ned(R, t, att, ned)
                rec.update(n=round(float(pos[0]), 4), e=round(float(pos[1]), 4),
                           d=round(float(pos[2]), 4), heading_rad=round(heading, 4),
                           range_m=round(float(np.linalg.norm(t)), 3), reproj_px=round(err, 3),
                           quad_ned=[round(v, 3) for v in ned],
                           quad_att=[round(v, 5) for v in att])
            stats["images"] += 1
            if "n" in rec:
                stats["fixes"] += 1
                stats["last"] = {k: rec[k] for k in ("sim_time", "n", "e", "d", "reproj_px")}
            f.write(json.dumps(rec) + "\n")
            f.flush()


if __name__ == "__main__":
    main()
