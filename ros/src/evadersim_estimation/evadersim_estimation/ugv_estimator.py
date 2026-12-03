"""Car estimator: beacon observations + UAV pose (TF) -> car pose in the map frame.

Each observation is placed with the camera pose at the observation's capture stamp
(tf2 interpolates between the mavros poses), not the latest pose. Callbacks never
block: observations wait in a short queue until the UAV pose has passed their stamp,
and are dropped if it hasn't within tf_wait_s of sim time. Height comes from the PnP
range alone (baro fusion is deferred). No motion filter yet: odometry is published
once per valid fix.
"""
import collections
import math

import numpy as np
import rclpy
from evadersim_interfaces.msg import BeaconObservation, TrackStatus
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from evadersim_perception.beacon import quat_to_matrix, quat_xyzw


class UgvEstimator(Node):
    def __init__(self):
        super().__init__("ugv_estimator")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("uav_frame", "uav/base_link")
        self.declare_parameter("car_frame", "ugv/base_link")
        self.declare_parameter("tf_wait_s", 0.2)        # sim seconds an observation may wait for the UAV pose
        self.declare_parameter("lost_after_s", 0.5)     # ConOps: lost lock after 0.5 s without a fix
        self.declare_parameter("status_rate_hz", 10.0)
        self.declare_parameter("pair_rate_hz", 100.0)   # how often waiting observations are retried
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.map, self.uav, self.car = p("map_frame"), p("uav_frame"), p("car_frame")
        self.tf_wait_ns = int(p("tf_wait_s") * 1e9)
        self.lost_after = p("lost_after_s")
        self.tf = Buffer(cache_time=Duration(seconds=10.0))
        self.listener = TransformListener(self.tf, self, spin_thread=True)
        self.tf_out = TransformBroadcaster(self)
        self.odom = self.create_publisher(Odometry, "/ugv/odom", 10)
        self.status = self.create_publisher(TrackStatus, "/ugv/track_status", 10)
        self.create_subscription(BeaconObservation, "/uav/beacon/observation", self.on_obs, 10)
        self.create_timer(1.0 / p("pair_rate_hz"), self.pair)
        self.create_timer(1.0 / p("status_rate_hz"), self.publish_status)
        self.waiting = collections.deque(maxlen=64)
        self.last_fix = None        # rclpy Time of the last valid fix
        self.height = math.nan      # UAV height above the beacon plane at the last fix
        self.unpaired = 0

    def on_obs(self, obs):
        if obs.pose_valid:
            self.waiting.append(obs)

    def pair(self):
        """Place every waiting observation whose UAV pose has arrived; drop stale ones."""
        now_ns = self.get_clock().now().nanoseconds
        while self.waiting:
            obs = self.waiting[0]
            stamp = Time.from_msg(obs.header.stamp)
            try:
                cam = self.tf.lookup_transform(self.map, obs.header.frame_id, stamp)
                uav = self.tf.lookup_transform(self.map, self.uav, stamp)
            except TransformException as e:
                if now_ns - stamp.nanoseconds <= self.tf_wait_ns:
                    return      # pose not there yet; try again next tick
                self.waiting.popleft()
                self.unpaired += 1
                self.get_logger().warn(f"no UAV pose at the frame stamp ({self.unpaired} so far): {e}",
                                       throttle_duration_sec=5.0)
                continue
            self.waiting.popleft()
            self.place(obs, stamp, cam, uav)

    def place(self, obs, stamp, cam, uav):
        r, t = cam.transform.rotation, cam.transform.translation
        R_mc = quat_to_matrix(r.x, r.y, r.z, r.w)
        o = obs.pose.pose
        R_cb = quat_to_matrix(o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w)
        p_map = R_mc @ np.array([o.position.x, o.position.y, o.position.z]) + np.array([t.x, t.y, t.z])
        x_axis = R_mc @ R_cb[:, 0]
        yaw = math.atan2(x_axis[1], x_axis[0])   # ENU, from east toward north
        qx, qy, qz, qw = quat_xyzw(np.array([[math.cos(yaw), -math.sin(yaw), 0.0],
                                             [math.sin(yaw), math.cos(yaw), 0.0],
                                             [0.0, 0.0, 1.0]]))
        od = Odometry()
        od.header.stamp = obs.header.stamp
        od.header.frame_id = self.map
        od.child_frame_id = self.car
        od.pose.pose.position.x, od.pose.pose.position.y, od.pose.pose.position.z = (float(v) for v in p_map)
        od.pose.pose.orientation.x, od.pose.pose.orientation.y = qx, qy
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = qz, qw
        od.pose.covariance[0] = -1.0    # covariance not estimated yet (unmeasured)
        od.twist.covariance[0] = -1.0   # no velocity estimate yet
        self.odom.publish(od)
        tf = TransformStamped()
        tf.header, tf.child_frame_id = od.header, self.car
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = (float(v) for v in p_map)
        tf.transform.rotation = od.pose.pose.orientation
        self.tf_out.sendTransform(tf)
        self.last_fix = stamp
        self.height = float(uav.transform.translation.z - p_map[2])

    def publish_status(self):
        now = self.get_clock().now()
        st = TrackStatus()
        st.header.stamp = now.to_msg()
        st.header.frame_id = self.map
        if self.last_fix is None:
            st.state = TrackStatus.ACQUIRING
        else:
            age = now - self.last_fix
            st.time_since_fix = age.to_msg()
            st.state = TrackStatus.LOCKED if age.nanoseconds * 1e-9 <= self.lost_after else TrackStatus.LOST
        st.height_above_beacon_m = self.height
        st.height_variance_m2 = -1.0    # unmeasured
        self.status.publish(st)


def main():
    rclpy.init()
    rclpy.spin(UgvEstimator())


if __name__ == "__main__":
    main()
