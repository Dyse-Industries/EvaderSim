"""Companion process for simulation.

Reads the downward camera over Gazebo transport and the quad's attitude and local
position over MAVLink, estimates the car position with beacon.py and writes one JSON
line per image with a beacon fix.
"""
import argparse
import json
import threading
import time

import numpy as np
from gz.msgs10.camera_info_pb2 import CameraInfo
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node
from pymavlink import mavutil

import beacon


class QuadState:
    def __init__(self, url):
        self.lock = threading.Lock()
        self.att = None
        self.ned = None
        self.m = mavutil.mavlink_connection(url, source_system=191)
        self.m.wait_heartbeat(timeout=120)
        for msgid in (30, 32):  # ATTITUDE, LOCAL_POSITION_NED at 50 Hz
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                         511, 0, msgid, 20000, 0, 0, 0, 0, 0)
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            msg = self.m.recv_match(type=["ATTITUDE", "LOCAL_POSITION_NED"], blocking=True, timeout=1)
            if msg is None:
                continue
            with self.lock:
                if msg.get_type() == "ATTITUDE":
                    self.att = (msg.roll, msg.pitch, msg.yaw)
                else:
                    self.ned = (msg.x, msg.y, msg.z)

    def get(self):
        with self.lock:
            return self.att, self.ned


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mav", default="tcp:127.0.0.1:5762")
    ap.add_argument("--image-topic", default="/downcam/image")
    ap.add_argument("--info-topic", default="/downcam/camera_info")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    quad = QuadState(args.mav)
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

    stats = {"images": 0, "fixes": 0, "last": None, "t": time.time()}
    print(f"companion: writing {args.out}", flush=True)
    with open(args.out, "a") as f:
        while True:
            if time.time() - stats["t"] >= 2.0:
                print(f"companion: images={stats['images']} fixes={stats['fixes']} last={stats['last']}", flush=True)
                stats["t"] = time.time()
            with cond:
                cond.wait(timeout=1.0)
                msg, latest["img"] = latest["img"], None
            if msg is None or latest["K"] is None:
                continue
            att, ned = quad.get()
            if att is None or ned is None:
                continue
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width)
            pts = beacon.detect_leds(img)
            stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            rec = {"sim_time": round(stamp, 4), "n_blobs": int(len(pts))}
            sol = beacon.solve_beacon(pts, latest["K"])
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
