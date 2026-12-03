"""Record Gazebo ground-truth poses of named models as local-NED JSON lines.

    python3 -m harness.truth_logger --world air_ground --out results/find_car/2m_north/truth.jsonl
"""
import argparse
import threading
import time

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

from harness.frames import enu_pose_to_ned
from harness.record import append


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default="air_ground")
    ap.add_argument("--models", default="car,iris")
    ap.add_argument("--period", type=float, default=0.02, help="min sim seconds between records")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    names = set(args.models.split(","))
    f = open(args.out, "a")
    lock = threading.Lock()
    last = {"t": -1.0, "n": 0, "rec": None}

    def on_pose(msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        if t - last["t"] < args.period:
            return
        rec = {"sim_time": round(t, 4)}
        for p in msg.pose:
            if p.name in names:
                rec[p.name] = enu_pose_to_ned(p.position, p.orientation)
        if len(rec) > 1:
            last["t"] = t
            last["n"] += 1
            last["rec"] = rec
            with lock:
                append(f, rec)

    node = Node()
    node.subscribe(Pose_V, f"/world/{args.world}/pose/info", on_pose)
    print(f"truth_logger: writing {args.out}", flush=True)
    while True:
        time.sleep(5)
        print(f"truth_logger: records={last['n']} latest={last['rec']}", flush=True)


if __name__ == "__main__":
    main()
