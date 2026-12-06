"""Record the ROS car estimate as estimates.jsonl.

Writes local NED (north, east, down) from the map frame (ENU), heading from north,
and the quad's NED position at the fix stamp from TF. Runs in the companion image with
/sim mounted. Callbacks never block on TF; fixes wait until the quad pose at their stamp
has arrived.

    python3 -m evadersim_py.ros_estimates --out results/track/<case>/estimates.jsonl
"""

import argparse
import json
import math
from pathlib import Path
from typing import TextIO

import rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from evader_interfaces.msg import BeaconObservation

KEEP_NS = 5_000_000_000


class Recorder(Node):
    """Records beacon observations and car odometry as the estimate JSON lines."""

    def __init__(self, out: TextIO) -> None:
        """Record into out and subscribe to the observation, car odometry, and map TF."""
        super().__init__(
            "estimate_recorder",
            parameter_overrides=[rclpy.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)],
        )
        self.f = out
        self.tf = Buffer(cache_time=Duration(seconds=10.0))
        self.listener = TransformListener(self.tf, self, spin_thread=True)
        self.obs = {}  # stamp ns -> (n_blobs, range_m, reproj_px)
        self.fixes = {}  # stamp ns -> fix record waiting for its observation or quad pose
        self.create_subscription(
            BeaconObservation, "/uav/beacon/observation", self.on_obs, qos_profile_sensor_data
        )
        self.create_subscription(Odometry, "/ugv/odom", self.on_odom, 50)
        self.create_timer(0.02, self.flush)

    def on_obs(self, o: BeaconObservation) -> None:
        """Store one beacon observation, and write a blob-count line when the pose is invalid."""
        ns = Time.from_msg(o.header.stamp).nanoseconds
        p = o.pose.pose.position
        rng = math.sqrt(p.x**2 + p.y**2 + p.z**2) if o.pose_valid else None
        self.obs[ns] = (o.n_blobs, rng, o.reprojection_rms_px if o.pose_valid else None)
        if not o.pose_valid:
            self.write({"sim_time": round(ns * 1e-9, 4), "n_blobs": int(o.n_blobs)})

    def on_odom(self, od: Odometry) -> None:
        """Store one car odometry fix until its observation and quad pose are both in."""
        p, o = od.pose.pose.position, od.pose.pose.orientation
        yaw_enu = math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))
        heading = math.atan2(math.sin(math.pi / 2 - yaw_enu), math.cos(math.pi / 2 - yaw_enu))
        ns = Time.from_msg(od.header.stamp).nanoseconds
        self.fixes[ns] = {
            "sim_time": round(ns * 1e-9, 4),
            "n": round(p.y, 4),
            "e": round(p.x, 4),
            "d": round(-p.z, 4),
            "heading_rad": round(heading, 4),
        }

    def flush(self) -> None:
        """Write every fix that has its observation and the quad pose at its stamp."""
        now = self.get_clock().now().nanoseconds
        for ns in sorted(self.fixes):
            if ns not in self.obs:
                continue
            try:
                q = self.tf.lookup_transform(
                    "map", "uav/base_link", Time(nanoseconds=ns)
                ).transform.translation
            except TransformException:
                continue
            rec = self.fixes.pop(ns)
            n_blobs, rng, err = self.obs[ns]
            # The filter publishes on frames without a pose fix too; range and RMS are then None.
            rec.update(
                n_blobs=int(n_blobs),
                range_m=None if rng is None else round(rng, 3),
                reproj_px=None if err is None else round(err, 3),
                quad_ned=[round(q.y, 3), round(q.x, 3), round(-q.z, 3)],
            )
            self.write(rec)
        for d in (self.obs, self.fixes):
            for k in [k for k in d if k < now - KEEP_NS]:
                del d[k]

    def write(self, rec: dict[str, object]) -> None:
        """Append one estimate record as a JSON line and flush it."""
        self.f.write(json.dumps(rec) + "\n")
        self.f.flush()


def main() -> None:
    """Record estimates to the given JSON-lines path until the process stops."""
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    rclpy.init()
    with Path(a.out).open("a") as out:
        rclpy.spin(Recorder(out))


if __name__ == "__main__":
    main()
