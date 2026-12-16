#!/usr/bin/env python
"""Beacon detector: one camera's frames in, one BeaconObservation per frame out.

Stateless per frame. Knows nothing about the UAV pose; the observation is in the
camera optical frame and stamped with the frame's capture time.
"""

import numpy as np
import rclpy
from rclpy.exceptions import ParameterUninitializedException
from rclpy.executors import ExternalShutdownException
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from evader_msg_io import Ros2BeaconObservationPub
from evader_msg_io.urdf_config import beacon_params_from_urdf, installed_urdf_text
from evader_py.estimation import beacon_detector as beacon
from evader_py.estimation.rover_config import (
    encode_record,
    resolve_rover,
    resolved_config_record,
)
from evader_py.perception.model import BeaconParams, CameraParams
from evader_py.perception.solvers import detect_led_centroids, solve_beacon_pnp_camera


def optional_parameter(node: Node, name: str) -> object | None:
    """Value of a parameter declared with a type and no default; None when nobody set it."""
    try:
        return node.get_parameter(name).value
    except ParameterUninitializedException:
        return None


class BeaconDetector(LifecycleNode):
    """Publishes one beacon observation per camera frame while a goal has activated it."""

    def __init__(self) -> None:
        """Declare the detector parameters. Subscriptions are created on configure."""
        super().__init__("beacon_detector")
        self.declare_parameter("camera_frame", "uav/bore_ir_optical")
        self.declare_parameter("threshold", 200)
        self.declare_parameter("min_blob_area_px", 1)
        self.declare_parameter("max_blob_area_px", 400)
        # Which rover the camera is looking at: a rover registry name (evader_py.estimation.defaults).
        # No default: the field rover has no registry entry yet, so the node refuses to start.
        self.declare_parameter("rover_model", Parameter.Type.STRING)
        # Optional override of the registry's LED layout (x, y, z per LED, metres, flattened).
        self.declare_parameter("led_layout_m", Parameter.Type.DOUBLE_ARRAY)
        # Bring-up: max reprojection error (px) for SQPnP acceptance.
        self.declare_parameter("max_reproj_px", 5.0)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.frame = p("camera_frame")
        self.thr, self.amin, self.amax = (
            p("threshold"),
            p("min_blob_area_px"),
            p("max_blob_area_px"),
        )
        urdf_text = installed_urdf_text(p("rover_model"))
        led_override = optional_parameter(self, "led_layout_m")
        rover = resolve_rover(
            p("rover_model"),
            description=urdf_text,
            led_layout_m=led_override,
        )
        if urdf_text is not None:
            self.beacon, _ = beacon_params_from_urdf(
                urdf_text,
                led_layout_override=list(led_override) if led_override is not None else None,
            )
        else:
            self.beacon = BeaconParams(
                leds_beacon_m=tuple(tuple(float(v) for v in row) for row in rover.led_layout_body)
            )
        self.layout = self.beacon.points
        self.max_reproj_px = float(p("max_reproj_px"))
        self.cam_params: CameraParams | None = None
        self.K = self.dist = None
        self.pub = None
        self.active = False
        self.configured = False
        self._camera_info_logged = False
        # Latched once, so every bag records the layout this node solved with.
        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.config_pub = self.create_publisher(String, "~/resolved_config", latched)
        record = resolved_config_record(rover, node=self.get_fully_qualified_name())
        self.config_pub.publish(String(data=encode_record(record)))
        self.get_logger().info(
            f"rover_model={rover.model} led_layout_m from {rover.layout_source}: "
            f"{np.round(self.layout, 4).tolist()}"
        )

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Subscribe to the camera. Publishing waits for activate."""
        ret = super().on_configure(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret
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
