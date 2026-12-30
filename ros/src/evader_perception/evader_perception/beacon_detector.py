#!/usr/bin/env python
"""Beacon detector: one camera's frames in, one BeaconObservation per frame out.

Stateless per frame. Knows nothing about the UAV pose; the observation is in the
camera optical frame and stamped with the frame's capture time.
"""

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.srv import GetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.qos import qos_profile_sensor_data
from rclpy.subscription import Subscription
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

from evader_interfaces.msg import CropRegion
from evader_py.perception import beacon_detector as beacon
from evader_py.perception.model import BeaconParams, CameraParams
from evader_py.perception.solvers import BeaconPnpSolver, detect_led_centroids
from evader_ros.models import ModelRecord
from evader_ros.msg_io import Ros2BeaconObservationPub


class BeaconDetector(LifecycleNode):
    """Publishes one beacon observation per camera frame while a goal has activated it."""

    def __init__(self, **node_kwargs: object) -> None:
        """Declare the detector parameters. Subscriptions are created on configure."""
        super().__init__("beacon_detector", **node_kwargs)
        client = self.create_client(GetParameters, "/ugv/goal_server/get_parameters")
        client.wait_for_service(timeout_sec=10.0)
        reply = client.call_async(GetParameters.Request(names=["robot"]))
        rclpy.spin_until_future_complete(self, reply, timeout_sec=10.0)
        if not reply.done():
            raise RuntimeError("/ugv/goal_server did not answer, so the rover name is unknown")
        robot = reply.result().values[0].string_value
        self.declare_parameter("camera_frame", "uav/bore_ir_optical")
        self.declare_parameter("threshold", 200)
        self.declare_parameter("min_blob_area_px", 1)
        self.declare_parameter("max_blob_area_px", 400)
        # Bring-up: max reprojection error (px) for SQPnP acceptance.
        self.declare_parameter("max_reproj_px", 5.0)
        # Padding (m, at the beacon's range) around the LEDs in the published crop region.
        self.declare_parameter("crop_pad_m", 0.29)
        self.declare_parameter("autostart", False)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.frame = p("camera_frame")
        self.thr, self.amin, self.amax = (
            int(p("threshold")),
            int(p("min_blob_area_px")),
            int(p("max_blob_area_px")),
        )
        self.beacon = BeaconParams.from_robot(robot)
        self.layout = self.beacon.points
        self.max_reproj_px = float(p("max_reproj_px"))
        self.crop_pad_m = float(p("crop_pad_m"))
        self.cam_params: CameraParams | None = None
        self.K = self.dist = None
        self._cam_info_key: tuple[object, ...] | None = None
        self._solver: BeaconPnpSolver | None = None
        self._image_sub: Subscription | None = None
        self.pub = None
        self.crop_pub = None
        self.vision_pose_pub = None
        self._map_frame = str(self.declare_parameter("map_frame", "map").value)
        self._vision_pose_topic = str(
            self.declare_parameter("vision_pose_topic", "/ugv/mavros/vision_pose/pose").value
        )
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self.active = False
        self.configured = False
        self._camera_info_logged = False
        self.record = ModelRecord(self)
        self.record.record("beacon", self.beacon)
        self.get_logger().info(f"led_layout_m: {np.round(self.layout, 4).tolist()}")
        if (
            self.get_parameter("autostart").value
            and self.trigger_configure() == TransitionCallbackReturn.SUCCESS
        ):
            self.trigger_activate()

    def _rebuild_solver(self) -> None:
        if self.cam_params is not None:
            self._solver = BeaconPnpSolver(
                self.beacon,
                self.cam_params,
                dist=self.dist,
                max_reproj_px=self.max_reproj_px,
            )

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Subscribe to camera info and create the observation publisher."""
        ret = super().on_configure(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret
        if not self.configured:
            self.create_subscription(CameraInfo, "camera_info", self.on_info, 10)
            self.pub = Ros2BeaconObservationPub(self, "observation")
            self.crop_pub = self.create_publisher(CropRegion, "crop", 10)
            self.vision_pose_pub = self.create_publisher(PoseStamped, self._vision_pose_topic, 10)
            self.configured = True
            self.get_logger().info("configured (camera_info, observation, crop)")
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Subscribe to the camera stream and allow observations out."""
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret
        if self._image_sub is None:
            self._image_sub = self.create_subscription(
                Image, "image_raw", self.on_image, qos_profile_sensor_data
            )
        self.active = True
        self.get_logger().info("activated")
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Stop publishing observations and release the camera subscription."""
        self.active = False
        if self._image_sub is not None:
            self.destroy_subscription(self._image_sub)
            self._image_sub = None
        self.get_logger().info("deactivated")
        return super().on_deactivate(state)

    def on_info(self, msg: CameraInfo) -> None:
        """Store camera intrinsics once (or on change) and build the cached PnP solver."""
        k = msg.k
        d_tuple = tuple(float(v) for v in msg.d)
        key = (
            int(msg.width),
            int(msg.height),
            float(k[0]),
            float(k[4]),
            float(k[2]),
            float(k[5]),
            d_tuple,
        )
        if key == self._cam_info_key:
            return
        first = self._cam_info_key is None
        self._cam_info_key = key
        self.K = np.array(k, dtype=np.float64).reshape(3, 3)
        self.dist = np.array(d_tuple, dtype=np.float64) if d_tuple else np.zeros(5)
        self.cam_params = CameraParams(
            width_px=int(msg.width),
            height_px=int(msg.height),
            fx=float(k[0]),
            fy=float(k[4]),
            cx=float(k[2]),
            cy=float(k[5]),
        )
        self._rebuild_solver()
        if first and not self._camera_info_logged:
            self._camera_info_logged = True
            self.get_logger().info(
                f"camera_info {msg.width}x{msg.height} frame={msg.header.frame_id or self.frame}"
            )

    def on_image(self, msg: Image) -> None:
        """Detect LEDs in this frame and publish the beacon observation."""
        solver = self._solver
        if not self.active or self.pub is None or solver is None:
            return
        if msg.encoding not in ("mono8", "8UC1"):
            self.get_logger().error(
                f"expected mono8, got {msg.encoding}", throttle_duration_sec=5.0
            )
            return
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, : msg.width]
        pts = detect_led_centroids(img, thresh=self.thr, min_area=self.amin, max_area=self.amax)
        sol = solver.solve(pts)
        if sol is None:
            self.pub.publish(msg.header.stamp, frame_id=self.frame, centroids_px=pts)
            self._publish_crop(msg.header.stamp, None)
            return
        R, t, ids, err = sol
        matched = pts[[i for i, lid in enumerate(ids) if lid >= 0]]
        self._publish_crop(msg.header.stamp, matched, float(t[2]))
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
        self._publish_vision_pose(msg.header.stamp, t, (qx, qy, qz, qw))

    def _publish_vision_pose(
        self, stamp: object, t_obs: np.ndarray, q_obs: tuple[float, float, float, float]
    ) -> None:
        """Transform the raw PnP pose into ``map_frame`` and publish to MAVROS ``vision_pose``."""
        if self.vision_pose_pub is None:
            return
        t_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
        try:
            tf = self._tf_buffer.lookup_transform(
                self._map_frame,
                self.frame,
                Time(nanoseconds=t_ns),
            )
        except TransformException:
            return
        t_cam = np.array(
            [
                tf.transform.translation.x,
                tf.transform.translation.y,
                tf.transform.translation.z,
            ],
            dtype=float,
        )
        r_cam = Rotation.from_quat(
            [
                tf.transform.rotation.x,
                tf.transform.rotation.y,
                tf.transform.rotation.z,
                tf.transform.rotation.w,
            ]
        )
        r_obs = Rotation.from_quat(list(q_obs))
        p_map = t_cam + r_cam.apply(np.asarray(t_obs, dtype=float))
        q_map = (r_cam * r_obs).as_quat()
        if not np.isfinite((*p_map, *q_map)).all():
            return
        out = PoseStamped()
        out.header.stamp = stamp
        out.header.frame_id = self._map_frame
        out.pose.position.x = float(p_map[0])
        out.pose.position.y = float(p_map[1])
        out.pose.position.z = float(p_map[2])
        out.pose.orientation.x = float(q_map[0])
        out.pose.orientation.y = float(q_map[1])
        out.pose.orientation.z = float(q_map[2])
        out.pose.orientation.w = float(q_map[3])
        self.vision_pose_pub.publish(out)

    def _publish_crop(
        self, stamp: object, matched_px: np.ndarray | None, range_m: float = 1.0
    ) -> None:
        """Padded bounds of the matched LEDs in the normalized image plane; invalid without a solve."""
        if self.crop_pub is None or self.crop_pub.get_subscription_count() == 0:
            return
        out = CropRegion()
        out.header.stamp = stamp
        out.header.frame_id = self.frame
        if matched_px is not None and len(matched_px):
            xy = cv2.undistortPoints(matched_px.reshape(-1, 1, 2), self.K, self.dist).reshape(-1, 2)
            pad_x = pad_y = self.crop_pad_m / range_m
            out.valid = True
            out.x_min = float(xy[:, 0].min() - pad_x)
            out.y_min = float(xy[:, 1].min() - pad_y)
            out.x_max = float(xy[:, 0].max() + pad_x)
            out.y_max = float(xy[:, 1].max() + pad_y)
        self.crop_pub.publish(out)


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
