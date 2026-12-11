#!/usr/bin/env python
"""TEMPORARY: fit the ground surface (evader_py.estimation.ground) live from detector pose fixes.

Not part of the companion launch. Start it by hand next to a bag replay:

    python3 -m evader_estimation.ground_fit --ros-args -p use_sim_time:=true -p beacon_offset_m:=0.13

Each valid beacon pose is placed in the map with the camera pose at its stamp (TF) and gives
one ground sample: the fix's map z minus beacon_offset_m (beacon origin height above ground).
Publishes the fit as JSON on /ugv/ground_surface (std_msgs/String) at most once a second,
when new samples arrived, so the replay bag records it.
"""

import collections
import json

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from evader_interfaces.msg import BeaconObservation
from evader_py.estimation.beacon_detector import quat_to_matrix
from evader_py.estimation.ground import GroundSurface
from evader_py.estimation.track import pose_fix


class GroundFit(Node):
    """Accumulate ground samples from pose fixes and publish the polynomial fit."""

    def __init__(self) -> None:
        """Declare parameters, the observation queue and the publisher."""
        super().__init__("ground_fit")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("beacon_offset_m", Parameter.Type.DOUBLE)
        self.declare_parameter("order", 2)
        self.declare_parameter("tf_wait_s", 0.5)
        self.map = self.get_parameter("map_frame").value
        self.offset = float(self.get_parameter("beacon_offset_m").value)
        self.tf_wait_ns = int(self.get_parameter("tf_wait_s").value * 1e9)
        order = int(self.get_parameter("order").value)
        self.ground = GroundSurface(order=order)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self, spin_thread=True)
        self.waiting = collections.deque(maxlen=64)
        self.published_count = 0
        self.pub = self.create_publisher(String, "/ugv/ground_surface", 10)
        self.create_subscription(BeaconObservation, "/uav/beacon/observation", self.on_obs, 10)
        self.create_timer(0.1, self.pair)
        self.create_timer(1.0, self.publish)
        self.get_logger().info(
            f"ground_fit: order={order} beacon_offset_m={self.offset} "
            f"min_samples={self.ground.min_samples}"
        )

    def on_obs(self, obs: BeaconObservation) -> None:
        """Queue observations that carry a detector pose."""
        if obs.pose_valid:
            self.waiting.append(obs)

    def pair(self) -> None:
        """Add a sample for each queued pose whose camera TF has arrived; drop stale ones."""
        now_ns = self.get_clock().now().nanoseconds
        while self.waiting:
            obs = self.waiting[0]
            stamp = Time.from_msg(obs.header.stamp)
            try:
                cam = self.tf.lookup_transform(self.map, obs.header.frame_id, stamp)
            except TransformException:
                if now_ns - stamp.nanoseconds <= self.tf_wait_ns:
                    return
                self.waiting.popleft()
                continue
            self.waiting.popleft()
            r, t = cam.transform.rotation, cam.transform.translation
            o = obs.pose.pose
            fix = pose_fix(
                (o.position.x, o.position.y, o.position.z),
                (o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w),
                quat_to_matrix(r.x, r.y, r.z, r.w),
                np.array([t.x, t.y, t.z]),
            )
            fitted = self.ground.count >= self.ground.min_samples
            self.ground.add(fix.x, fix.y, fix.z - self.offset)
            if not fitted and self.ground.count >= self.ground.min_samples:
                self.get_logger().info(f"first ground fit from {self.ground.count} samples")

    def publish(self) -> None:
        """Publish the current fit when samples arrived since the last one."""
        g = self.ground
        if g.count == self.published_count:
            return
        self.published_count = g.count
        record = {
            "count": g.count,
            "min_samples": g.min_samples,
            "scale_m": g.scale,
            "powers": g.powers,
            "coeff": [float(c) for c in g.coeff],
            "rms_residual_m": g.rms_residual() if g.count >= g.min_samples else None,
            "beacon_offset_m": self.offset,
        }
        self.pub.publish(String(data=json.dumps(record)))


def main() -> None:
    """Run until interrupted."""
    rclpy.init()
    node = GroundFit()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
