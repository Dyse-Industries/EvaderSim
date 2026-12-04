#!/usr/bin/env python
"""Car estimator: beacon observations + UAV pose (TF) -> car pose in the map frame.

Each observation is placed with the camera pose at the observation's capture stamp
(tf2 interpolates between the mavros poses), not the latest pose. Callbacks never
block: observations wait in a short queue until the UAV pose has passed their stamp,
and are dropped if it hasn't within tf_wait_s of sim time. Height comes from the PnP
range alone (baro fusion is deferred). The process is built here. Odometry is
still published once per valid fix; the filter is not called yet.

The process command is the car's manual command: its steering and throttle RC
channels as the car's flight controller reports them on /ugv/mavros/rc/in
(RC_CHANNELS, which carries an active RC override too), converted as ArduRover's
Manual mode converts them (evader_py.rc). The node asks the car for RC_CHANNELS
at rc_rate_hz. Until the first message the command is (0, 0).
"""
import collections
import math

import numpy as np
import rclpy
from evadersim_interfaces.msg import BeaconObservation, TrackStatus
from mavros_msgs.msg import RCIn
from mavros_msgs.srv import MessageInterval
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from evader_py.process import KINEMATIC, RK2, Model
from evader_py.rc import RcChannel, manual_command
from evader_py.scenes import example_parameters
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
        # The car's RC input: channel numbers and RCn_MIN, RCn_TRIM, RCn_MAX, RCn_DZ as set on the
        # car's flight controller. No default: the field values are unmeasured, so the field config
        # must set them. config/sim.yaml carries the sim car's (ArduRover defaults).
        self.declare_parameter("steer_channel", Parameter.Type.INTEGER)
        self.declare_parameter("throttle_channel", Parameter.Type.INTEGER)
        self.declare_parameter("steer_rc", Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter("throttle_rc", Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter("steering_reversed_when_reversing", True)   # Rover PILOT_STEER_T 0
        self.declare_parameter("rc_rate_hz", 20.0)      # matches the 0.05 s process step; not a measured need
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.steer_ch, self.throttle_ch = p("steer_channel"), p("throttle_channel")
        self.steer_rc, self.throttle_rc = RcChannel(*p("steer_rc")), RcChannel(*p("throttle_rc"))
        self.reverse_steer = p("steering_reversed_when_reversing")
        self.rc_rate_hz = p("rc_rate_hz")
        self.map, self.uav, self.car = p("map_frame"), p("uav_frame"), p("car_frame")
        self.tf_wait_ns = int(p("tf_wait_s") * 1e9)
        self.lost_after = p("lost_after_s")
        self.tf = Buffer(cache_time=Duration(seconds=10.0))
        self.listener = TransformListener(self.tf, self, spin_thread=True)
        self.tf_out = TransformBroadcaster(self)
        self.odom = self.create_publisher(Odometry, "/ugv/odom", 10)
        self.status = self.create_publisher(TrackStatus, "/ugv/track_status", 10)
        self.create_subscription(BeaconObservation, "/uav/beacon/observation", self.on_obs, 10)
        self.create_subscription(RCIn, "/ugv/mavros/rc/in", self.on_rc, 10)
        self.command = (0.0, 0.0)   # (steer, throttle) for predict; held between RC messages
        self.cli_interval = self.create_client(MessageInterval, "/ugv/mavros/set_message_interval")
        self.rc_requested = False
        self.rc_timer = self.create_timer(2.0, self.request_rc)
        self.create_timer(1.0 / p("pair_rate_hz"), self.pair)
        self.create_timer(1.0 / p("status_rate_hz"), self.publish_status)
        # Exercise rate used by the notebooks. Not a measured vehicle rate.
        self.process = Model(example_parameters(), 0.05, KINEMATIC, RK2)
        self.waiting = collections.deque(maxlen=64)
        self.last_fix = None        # rclpy Time of the last valid fix
        self.height = math.nan      # UAV height above the beacon plane at the last fix
        self.unpaired = 0

    def request_rc(self):
        """Ask the car for RC_CHANNELS (message 65) until it accepts. Never blocks."""
        if self.rc_requested or not self.cli_interval.service_is_ready():
            return
        self.rc_requested = True
        future = self.cli_interval.call_async(MessageInterval.Request(message_id=65, message_rate=self.rc_rate_hz))
        future.add_done_callback(self.on_rc_interval)

    def on_rc_interval(self, future):
        result = future.result()
        if result is not None and result.success:
            self.rc_timer.cancel()
            return
        self.rc_requested = False
        self.get_logger().warn("car did not accept the RC_CHANNELS rate request; retrying", throttle_duration_sec=10.0)

    def on_rc(self, msg):
        n = max(self.steer_ch, self.throttle_ch)
        if len(msg.channels) < n:
            return
        self.command = manual_command(msg.channels[self.steer_ch - 1], msg.channels[self.throttle_ch - 1],
                                      self.steer_rc, self.throttle_rc, self.reverse_steer)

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
