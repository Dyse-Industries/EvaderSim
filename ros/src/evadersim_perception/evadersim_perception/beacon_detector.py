"""Beacon detector: one camera's frames in, one BeaconObservation per frame out.

Stateless per frame. Knows nothing about the UAV pose; the observation is in the
camera optical frame and stamped with the frame's capture time.
"""
import numpy as np
import rclpy
from evadersim_interfaces.msg import BeaconObservation
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from evadersim_perception import beacon


class BeaconDetector(Node):
    def __init__(self):
        super().__init__("beacon_detector")
        self.declare_parameter("camera_frame", "uav/bore_ir_optical")
        self.declare_parameter("threshold", 200)
        self.declare_parameter("min_blob_area_px", 1)
        self.declare_parameter("max_blob_area_px", 400)
        # LED positions in the beacon frame (x forward, y left, z up), metres, flattened x,y,z per LED.
        self.declare_parameter("led_layout_m", [0.18, 0.0, 0.0, -0.15, 0.10, 0.0, -0.15, -0.10, 0.0, -0.03, 0.0, 0.0])
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.frame = p("camera_frame")
        self.thr, self.amin, self.amax = p("threshold"), p("min_blob_area_px"), p("max_blob_area_px")
        self.layout = np.array(p("led_layout_m"), dtype=np.float64).reshape(-1, 3)
        self.K = self.dist = None
        self.create_subscription(CameraInfo, "camera_info", self.on_info, 10)
        self.create_subscription(Image, "image_raw", self.on_image, qos_profile_sensor_data)
        self.pub = self.create_publisher(BeaconObservation, "observation", 10)

    def on_info(self, msg):
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.dist = np.array(msg.d, dtype=np.float64) if len(msg.d) else np.zeros(5)

    def on_image(self, msg):
        if self.K is None:
            return
        if msg.encoding not in ("mono8", "8UC1"):
            self.get_logger().error(f"expected mono8, got {msg.encoding}", throttle_duration_sec=5.0)
            return
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width]
        pts = beacon.detect_leds(img, self.thr, self.amin, self.amax)
        obs = BeaconObservation()
        obs.header.stamp = msg.header.stamp     # capture time
        obs.header.frame_id = self.frame
        obs.n_blobs = len(pts)
        obs.centroids_px = [Point(x=float(u), y=float(v)) for u, v in pts]
        obs.led_ids = [-1] * len(pts)
        sol = beacon.solve_beacon(pts, self.layout, self.K, self.dist)
        if sol is not None:
            R, t, ids, err = sol
            obs.led_ids = ids
            obs.pose_valid = True
            obs.pose.pose.position = Point(x=float(t[0]), y=float(t[1]), z=float(t[2]))
            x, y, z, w = beacon.quat_xyzw(R)
            obs.pose.pose.orientation.x, obs.pose.pose.orientation.y = float(x), float(y)
            obs.pose.pose.orientation.z, obs.pose.pose.orientation.w = float(z), float(w)
            obs.pose.covariance[0] = -1.0   # covariance not estimated yet (unmeasured)
            obs.reprojection_rms_px = float(err)
        self.pub.publish(obs)


def main():
    rclpy.init()
    rclpy.spin(BeaconDetector())


if __name__ == "__main__":
    main()
