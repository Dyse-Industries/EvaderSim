"""Record Gazebo ground-truth poses of named models as local-NED JSON lines.

Also republishes the quad and rover poses on Gazebo topics the clock bridge turns
into ROS, so Foxglove can draw where each vehicle has been. The world frame is ENU,
the same frame as the companion map.

python3 -m evadersim_py.truth_logger --world air_ground --out results/track/<case>/truth.jsonl
"""

import argparse
import logging
import sys
import threading
import time
from pathlib import Path
from typing import Any

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

from evadersim_py.enu_to_ned import enu_pose_to_ned
from evadersim_py.harness_jsonl import append

log = logging.getLogger(__name__)

# Gazebo model name -> topic ros_gz_bridge maps to a PoseStamped in the map frame.
POSE_TOPICS = {"rover": "/evader/ugv/pose", "quad": "/evader/uav/pose"}


def vehicle_publishers(node: Any) -> dict[str, Any]:
    """Advertise one ENU pose topic per vehicle. Missing topics are logged and skipped."""
    from gz.msgs10.pose_pb2 import Pose

    pubs: dict[str, Any] = {}
    for name, topic in POSE_TOPICS.items():
        try:
            pub = node.advertise(topic, Pose)
        except Exception:
            log.exception(f"could not advertise {topic}")
            continue
        if not pub:
            log.error(f"could not advertise {topic}")
            continue
        pubs[name] = pub
        log.info(f"advertising {topic}")
    return pubs


def publish_pose(pub: Any, src: Any, sec: int, nsec: int) -> None:
    """Publish one model pose with frame_id map, which ros_gz_bridge reads from the header."""
    from gz.msgs10.pose_pb2 import Pose

    out = Pose()
    out.position.CopyFrom(src.position)
    out.orientation.CopyFrom(src.orientation)
    out.header.stamp.sec = sec
    out.header.stamp.nsec = nsec
    entry = out.header.data.add()
    entry.key = "frame_id"
    entry.value.append("map")
    pub.publish(out)


def main() -> None:
    """Subscribe to world poses and append local-NED truth for the named models."""
    logging.basicConfig(level=logging.INFO, format="%(message)s", stream=sys.stdout)
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default="air_ground")
    ap.add_argument("--models", default="rover,quad")
    ap.add_argument("--period", type=float, default=0.02, help="min sim seconds between records")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    names = set(args.models.split(","))
    with Path(args.out).open("a") as f:
        lock = threading.Lock()
        last = {"t": -1.0, "n": 0, "rec": None}
        node = Node()
        pubs = vehicle_publishers(node)

        def on_pose(msg: Any) -> None:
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
                sec, nsec = int(msg.header.stamp.sec), int(msg.header.stamp.nsec)
                for pose in msg.pose:
                    pub = pubs.get(pose.name)
                    if pub is not None:
                        publish_pose(pub, pose, sec, nsec)

        node.subscribe(Pose_V, f"/world/{args.world}/pose/info", on_pose)
        log.info(f"writing {args.out}")
        while True:
            time.sleep(5)
            log.info(f"records={last['n']} latest={last['rec']}")


if __name__ == "__main__":
    main()
