#!/usr/bin/env python
"""Beacon detector: one camera's frames in, one BeaconObservation per frame out.

Stateless per frame. Knows nothing about the UAV pose; the observation is in the
camera optical frame and stamped with the frame's capture time.
"""

from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from rclpy.exceptions import ParameterUninitializedException
from rclpy.executors import ExternalShutdownException
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from evader_msg_io import Ros2BeaconObservationPub
from evader_py.estimation import beacon_detector as beacon
from evader_py.estimation.defaults import SIM_LED_TRIANGLES
from evader_py.estimation.rover_config import (
    DESCRIPTION_PACKAGE,
    description_relpath,
    encode_record,
    resolve_rover,
    resolved_config_record,
)


def optional_parameter(node: Node, name: str) -> object | None:
    """Value of a parameter declared with a type and no default; None when nobody set it."""
    try:
        return node.get_parameter(name).value
    except ParameterUninitializedException:
        return None


def installed_description(model: str | None) -> str | None:
    """The rover's URDF from the evader_description share; None when not installed."""
    if not model:
        return None
    try:
        share = Path(get_package_share_directory(DESCRIPTION_PACKAGE))
    except PackageNotFoundError:
        return None
    path = share / description_relpath(model)
    return path.read_text() if path.is_file() else None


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
        # LED index triples the solver may solve from, flattened.
        self.declare_parameter("led_triangles", [i for tri in SIM_LED_TRIANGLES for i in tri])
        # Bring-up: match gate, pose acceptance RMS, LEDs that must match.
        # min_matched=4 matches the 4-LED shared-edge layout. Not tuned on sim or field.
        self.declare_parameter("match_gate_px", 3.0)
        self.declare_parameter("max_rms_px", 1.0)
        self.declare_parameter("min_matched", 4)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.frame = p("camera_frame")
        self.thr, self.amin, self.amax = (
            p("threshold"),
            p("min_blob_area_px"),
            p("max_blob_area_px"),
        )
        rover = resolve_rover(
            p("rover_model"),
            description=installed_description(p("rover_model")),
            led_layout_m=optional_parameter(self, "led_layout_m"),
        )
        self.layout = rover.led_layout_body
        flat = list(p("led_triangles"))
        self.triangles = [tuple(flat[i : i + 3]) for i in range(0, len(flat), 3)]
        self.gate, self.max_rms = p("match_gate_px"), p("max_rms_px")
        self.min_matched = p("min_matched")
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
        """Store the camera matrix and the distortion coefficients."""
        first = self.K is None
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.dist = np.array(msg.d, dtype=np.float64) if len(msg.d) else np.zeros(5)
        if first and not self._camera_info_logged:
            self._camera_info_logged = True
            self.get_logger().info(
                f"camera_info {msg.width}x{msg.height} frame={msg.header.frame_id or self.frame}"
            )

    def on_image(self, msg: Image) -> None:
        """Detect LEDs in this frame and publish the beacon observation."""
        if not self.active or self.pub is None or self.K is None:
            return
        if msg.encoding not in ("mono8", "8UC1"):
            self.get_logger().error(
                f"expected mono8, got {msg.encoding}", throttle_duration_sec=5.0
            )
            return
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, : msg.width]
        pts = beacon.detect_leds(img, self.thr, self.amin, self.amax)
        sol = beacon.solve_beacon(
            pts,
            self.layout,
            self.K,
            self.dist,
            self.triangles,
            beacon.SolveLimits(self.gate, self.max_rms, self.min_matched),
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
