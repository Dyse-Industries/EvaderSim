"""Record Gazebo ground-truth poses of named models as local-NED JSON lines.

Also republishes the quad and rover poses on Gazebo topics the clock bridge turns
into ROS, so Foxglove can draw where each vehicle has been. The world frame is ENU,
the same frame as the companion map.

python3 -m evadersim_py.gz.truth_logger --world air_ground --out results/runs/<id>/truth_<id>.jsonl
"""

import argparse
import json
import logging
import math
import sys
import threading
import time
from pathlib import Path
from typing import Any

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

log = logging.getLogger(__name__)

# Gazebo model name -> topic ros_gz_bridge maps to a PoseStamped in the map frame.
POSE_TOPICS = {"rover": "/evader/ugv/pose", "quad": "/evader/uav/pose"}
ADVERSARIES_TOPIC = "/evader/adversaries/poses"


def enu_pose_to_ned(position: Any, orientation: Any) -> dict[str, float]:
    """N = y, e = x, d = -z, yaw_ned = pi/2 - yaw_enu. Roll/pitch kept in the model (FLU) frame."""
    q = orientation
    yaw_enu = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    yaw_ned = math.atan2(math.sin(math.pi / 2 - yaw_enu), math.cos(math.pi / 2 - yaw_enu))
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    return {
        "n": round(position.y, 4),
        "e": round(position.x, 4),
        "d": round(-position.z, 4),
        "yaw_ned": round(yaw_ned, 4),
        "roll_enu": round(roll, 5),
        "pitch_enu": round(pitch, 5),
    }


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


def publish_pose_array(pub: Any, poses: list[Any], sec: int, nsec: int) -> None:
    """Publish a Pose_V (bridged as PoseArray) in the map frame."""
    out = Pose_V()
    out.header.stamp.sec = sec
    out.header.stamp.nsec = nsec
    entry = out.header.data.add()
    entry.key = "frame_id"
    entry.value.append("map")
    for src in poses:
        dst = out.pose.add()
        dst.CopyFrom(src)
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
        adv_names = sorted(n for n in names if n not in POSE_TOPICS)
        adv_pub = node.advertise(ADVERSARIES_TOPIC, Pose_V) if adv_names else None
        if adv_pub:
            log.info(f"advertising {ADVERSARIES_TOPIC} for {adv_names}")

        def on_pose(msg: Any) -> None:
            t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            if t - last["t"] < args.period:
                return
            rec = {"sim_time": round(t, 4)}
            by_name: dict[str, Any] = {}
            for p in msg.pose:
                if p.name in names:
                    rec[p.name] = enu_pose_to_ned(p.position, p.orientation)
                    by_name[p.name] = p
            if len(rec) > 1:
                last["t"] = t
                last["n"] += 1
                last["rec"] = rec
                with lock:
                    f.write(json.dumps(rec) + "\n")
                    f.flush()
                sec, nsec = int(msg.header.stamp.sec), int(msg.header.stamp.nsec)
                for name, pub in pubs.items():
                    pose = by_name.get(name)
                    if pose is not None:
                        publish_pose(pub, pose, sec, nsec)
                if adv_pub is not None:
                    adv_poses = [by_name[n] for n in adv_names if n in by_name]
                    if adv_poses:
                        publish_pose_array(adv_pub, adv_poses, sec, nsec)

        node.subscribe(Pose_V, f"/world/{args.world}/pose/info", on_pose)
        log.info(f"writing {args.out}")
        while True:
            time.sleep(5)
            log.info(f"records={last['n']} latest={last['rec']}")


if __name__ == "__main__":
    main()
