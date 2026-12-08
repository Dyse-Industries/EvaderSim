#!/usr/bin/env python
"""Map markers of the detector pose, for the Foxglove 3D view.

Each beacon observation with a pose is the beacon frame in the camera. This node
places that frame in the map with the camera TF at the frame stamp and publishes
``/uav/beacon/pose_reprojection``: an arrow on the beacon origin, and a sphere on
each LED. Those markers are the detection and camera model, set next to
``/ugv/path_actual`` to see whether the solve lands on the rover. The beacon origin
sits above the rover model origin by the beacon height.
"""

from __future__ import annotations

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from evader_interfaces.msg import BeaconObservation
from evader_perception.beacon_detector import installed_description, optional_parameter
from evader_py.estimation.beacon_detector import body_in_map, quat_to_matrix, quat_xyzw
from evader_py.estimation.reprojection import led_color
from evader_py.estimation.rover_config import resolve_rover

POSE_NS = "pose"
LED_NS = "leds"
ARROW_M = (0.45, 0.03, 0.03)


def _rgba(bgr: tuple[int, int, int]) -> ColorRGBA:
    """OpenCV BGR (0..255) as a marker color."""
    b, g, r = bgr
    return ColorRGBA(r=r / 255.0, g=g / 255.0, b=b / 255.0, a=1.0)


def _sphere(
    stamp: object, frame: str, index: int, xyz: np.ndarray, diameter: float, color: ColorRGBA
) -> Marker:
    """One LED sphere in the map."""
    marker = Marker()
    marker.header.stamp = stamp  # type: ignore[assignment]
    marker.header.frame_id = frame
    marker.ns = LED_NS
    marker.id = index
    marker.type = Marker.SPHERE
    marker.action = Marker.ADD
    marker.pose.position = Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))
    marker.pose.orientation.w = 1.0
    marker.scale.x = marker.scale.y = marker.scale.z = diameter
    marker.color = color
    return marker


def _arrow(
    stamp: object, frame: str, origin: np.ndarray, quat: tuple[float, float, float, float]
) -> Marker:
    """Beacon heading in the map, along the beacon x axis."""
    marker = Marker()
    marker.header.stamp = stamp  # type: ignore[assignment]
    marker.header.frame_id = frame
    marker.ns = POSE_NS
    marker.id = 0
    marker.type = Marker.ARROW
    marker.action = Marker.ADD
    marker.pose.position = Point(x=float(origin[0]), y=float(origin[1]), z=float(origin[2]))
    marker.pose.orientation.x = quat[0]
    marker.pose.orientation.y = quat[1]
    marker.pose.orientation.z = quat[2]
    marker.pose.orientation.w = quat[3]
    marker.scale.x, marker.scale.y, marker.scale.z = ARROW_M
    marker.color = ColorRGBA(r=1.0, g=0.0, b=1.0, a=1.0)
    return marker


def _clear(stamp: object, frame: str) -> Marker:
    """Remove every marker this node has published."""
    marker = Marker()
    marker.header.stamp = stamp  # type: ignore[assignment]
    marker.header.frame_id = frame
    marker.action = Marker.DELETEALL
    return marker


class PoseReprojection(Node):
    """Publishes the detector pose and its LEDs in the map while a layout is configured."""

    def __init__(self) -> None:
        """Declare the rover layout and subscribe to beacon observations."""
        super().__init__("pose_reprojection")
        self.declare_parameter("rover_model", Parameter.Type.STRING)
        self.declare_parameter("led_layout_m", Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter("led_radius_m", 0.035)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("tf_wait_s", 0.3)
        self.map = str(self.get_parameter("map_frame").value)
        self.diameter = 2.0 * float(self.get_parameter("led_radius_m").value)
        self.wait_ns = int(float(self.get_parameter("tf_wait_s").value) * 1e9)
        self.layout = self._layout()
        self.tf = Buffer(cache_time=Duration(seconds=10.0))
        self.listener = TransformListener(self.tf, self, spin_thread=True)
        self.pub = self.create_publisher(MarkerArray, "/uav/beacon/pose_reprojection", 10)
        self.create_subscription(BeaconObservation, "/uav/beacon/observation", self.on_obs, 10)
        self.pending: tuple[BeaconObservation, int] | None = None
        self.create_timer(0.05, self.tick)

    def _layout(self) -> np.ndarray | None:
        """The rover LED layout, or None when ``rover_model`` is unset."""
        model = optional_parameter(self, "rover_model")
        if not model:
            self.get_logger().error("rover_model is unset; pose markers will not publish")
            return None
        rover = resolve_rover(
            model,
            description=installed_description(str(model)),
            led_layout_m=optional_parameter(self, "led_layout_m"),
        )
        self.get_logger().info(f"rover_model={rover.model} markers from {rover.layout_source}")
        return rover.led_layout_body

    def on_obs(self, obs: BeaconObservation) -> None:
        """Hold the latest observation until its camera pose arrives."""
        if self.layout is None:
            return
        self.pending = (obs, self.get_clock().now().nanoseconds + self.wait_ns)

    def tick(self) -> None:
        """Publish the held observation, or drop it after ``tf_wait_s``."""
        if self.pending is None or self.layout is None:
            return
        obs, deadline = self.pending
        if self.publish(obs):
            self.pending = None
            return
        if self.get_clock().now().nanoseconds > deadline:
            self.pending = None

    def publish(self, obs: BeaconObservation) -> bool:
        """Publish markers for this observation. False when the camera TF is not in yet."""
        if not obs.pose_valid:
            self.pub.publish(MarkerArray(markers=[_clear(obs.header.stamp, self.map)]))
            return True
        frame = obs.header.frame_id
        try:
            cam = self.tf.lookup_transform(self.map, frame, Time.from_msg(obs.header.stamp))
        except TransformException:
            return False
        r, t = cam.transform.rotation, cam.transform.translation
        o = obs.pose.pose
        origin, rotation, points = body_in_map(
            quat_to_matrix(o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w),
            np.array([o.position.x, o.position.y, o.position.z]),
            quat_to_matrix(r.x, r.y, r.z, r.w),
            np.array([t.x, t.y, t.z]),
            self.layout,
        )
        stamp = obs.header.stamp
        markers = [_arrow(stamp, self.map, origin, quat_xyzw(rotation))]
        for index, xyz in enumerate(points):
            markers.append(
                _sphere(stamp, self.map, index + 1, xyz, self.diameter, _rgba(led_color(index)))
            )
        self.pub.publish(MarkerArray(markers=markers))
        return True


def main() -> None:
    """Run the pose-reprojection markers until the process is interrupted."""
    rclpy.init()
    node = PoseReprojection()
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
