#!/usr/bin/env python
"""Beacon detector: one camera's frames in, one BeaconObservation per frame out.

Stateless per frame. Knows nothing about the UAV pose; the observation is in the
camera optical frame and stamped with the frame's capture time.
"""

import numpy as np
import rclpy
from evader_description.client import Ros2ModelParamClient
from rclpy.executors import ExternalShutdownException
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from evader_py.estimation import beacon_detector as beacon
from evader_py.perception.model import BeaconParams, CameraParams
from evader_py.perception.solvers import detect_led_centroids, solve_beacon_pnp_camera
from evader_ros.models import ModelRecord
from evader_ros.msg_io import Ros2BeaconObservationPub


class BeaconDetector(LifecycleNode):
    """Publishes one beacon observation per camera frame while a goal has activated it."""

    def __init__(self) -> None:
        """Declare the detector parameters. Subscriptions are created on configure."""
        super().__init__("beacon_detector")
        self.declare_parameter("camera_frame", "uav/bore_ir_optical")
        self.declare_parameter("threshold", 200)
        self.declare_parameter("min_blob_area_px", 1)
        self.declare_parameter("max_blob_area_px", 400)
        # Bring-up: max reprojection error (px) for SQPnP acceptance.
        self.declare_parameter("max_reproj_px", 5.0)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.frame = p("camera_frame")
        self.thr, self.amin, self.amax = (
            p("threshold"),
            p("min_blob_area_px"),
            p("max_blob_area_px"),
        )
        # The LED layout of the beacon the camera sees; configure waits for the first one.
        self.beacon: BeaconParams | None = None
        self.layout: np.ndarray | None = None
        self.max_reproj_px = float(p("max_reproj_px"))
        self.cam_params: CameraParams | None = None
        self.K = self.dist = None
        self.pub = None
        self.active = False
        self.configured = False
        self._camera_info_logged = False
        self.record = ModelRecord(self)
        self.models = Ros2ModelParamClient(self)
        self.models.on_update("beacon", self.on_beacon)

    def on_beacon(self, text: str) -> None:
        """Solve with this LED layout from now on."""
        self.beacon = BeaconParams.from_json(text)
        self.record.record("beacon", self.beacon)
        self.layout = self.beacon.points
        self.get_logger().info(f"led_layout_m: {np.round(self.layout, 4).tolist()}")

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Subscribe to the camera. Publishing waits for activate."""
        ret = super().on_configure(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret
        if self.beacon is None:
            self.get_logger().error("no beacon model from /ugv/description yet")
            return TransitionCallbackReturn.FAILURE
        if not self.configured:
            self.create_subscription(CameraInfo, "camera_info", self.on_info, 10)
            self.create_subscription(Image, "image_raw", self.on_image, qos_profile_sensor_data)
            self.pub = Ros2BeaconObservationPub(self, "observation")
            self.configured = True
            self.get_logger().info("configured (camera_info, image_raw, observation)")
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Allow observations out."""
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret
        self.active = True
        self.get_logger().info("activated")
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Stop publishing observations."""
        self.active = False
        self.get_logger().info("deactivated")
        return super().on_deactivate(state)

    def on_info(self, msg: CameraInfo) -> None:
        """Store the camera matrix, distortion coefficients, and ``CameraParams``."""
        first = self.K is None
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.dist = np.array(msg.d, dtype=np.float64) if len(msg.d) else np.zeros(5)
        self.cam_params = CameraParams(
            width_px=int(msg.width),
            height_px=int(msg.height),
            fx=float(self.K[0, 0]),
            fy=float(self.K[1, 1]),
            cx=float(self.K[0, 2]),
            cy=float(self.K[1, 2]),
        )
        if first and not self._camera_info_logged:
            self._camera_info_logged = True
            self.get_logger().info(
                f"camera_info {msg.width}x{msg.height} frame={msg.header.frame_id or self.frame}"
            )

    def on_image(self, msg: Image) -> None:
        """Detect LEDs in this frame and publish the beacon observation."""
        if not self.active or self.pub is None or self.cam_params is None:
            return
        if msg.encoding not in ("mono8", "8UC1"):
            self.get_logger().error(
                f"expected mono8, got {msg.encoding}", throttle_duration_sec=5.0
            )
            return
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, : msg.width]
        pts = detect_led_centroids(
            img, thresh=int(self.thr), min_area=int(self.amin), max_area=int(self.amax)
        )
        sol = solve_beacon_pnp_camera(
            pts,
            self.beacon,
            self.cam_params,
            dist=self.dist,
            max_reproj_px=self.max_reproj_px,
        )
        if sol is None:
            self.pub.publish(msg.header.stamp, frame_id=self.frame, centroids_px=pts)
            return
        R, t, ids, err = sol
        qx, qy, qz, qw = beacon.quat_xyzw(R)
        self.pub.publish(
            msg.header.stamp,  # capture time
            frame_id=self.frame,
            centroids_px=pts,
            led_ids=ids,
            position_xyz=(float(t[0]), float(t[1]), float(t[2])),
            orientation_xyzw=(float(qx), float(qy), float(qz), float(qw)),
            reprojection_rms_px=float(err),
            pose_covariance_0=-1.0,  # unmeasured
        )


def main() -> None:
    """Run the beacon detector until the process is interrupted."""
    rclpy.init()
    node = BeaconDetector()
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
