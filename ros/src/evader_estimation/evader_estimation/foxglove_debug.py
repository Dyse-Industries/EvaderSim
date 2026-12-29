#!/usr/bin/env python
"""Foxglove debug views: trails, detector-pose markers and drawable poses on hidden topics.

This node only subscribes to what the system already publishes. The estimator, the
detector and the sim truth logger do not import it and do not publish for it. Every topic
it publishes starts with ``/_debug/``, which ROS treats as hidden, so ``ros2 bag record``
leaves them out unless ``--include-hidden-topics`` is set. foxglove_bridge shows them only
with its ``include_hidden`` parameter on (the companion launch sets it).

Trails (``nav_msgs/Path`` in the map, decimated by distance, republished on a timer):

- ``/_debug/ugv/path_estimate`` from ``/ugv/odom`` (final fused output)
- ``/_debug/ugv/path_companion`` from ``/ugv/ugv_estimator/odom`` (companion RoverEkf)
- ``/_debug/ugv/path_rover_ekf3`` from ``/ugv/mavros/local_position/odom`` (ArduRover EKF3)
- ``/_debug/ugv/path_actual`` from ``/sim/ugv/pose`` (sim only; nothing arrives in the field)
- ``/_debug/uav/path`` from ``/uav/mavros/local_position/odom``, or from ``/sim/uav/pose``
  with ``uav_path_source: sim``
- ``/_debug/uav/path_actual`` from ``/sim/uav/pose`` (sim only; quad Gazebo truth)

``/_debug/uav/target`` is a sphere at the target ArduCopter says it is tracking
(``/uav/mavros/setpoint_raw/target_global``), with a line to it from the quad. It is drawn
at the quad's height because the message altitude is above sea level, not map z.

Detector pose: each beacon observation with a pose is placed in the map with the camera
TF at its frame stamp, and published as ``/_debug/beacon/pose`` (an arrow on the beacon
origin and a sphere per LED) and ``/_debug/beacon/odom``. The observation's pose covariance
is unmeasured, so that odometry carries a zero covariance and draws no ellipse.

``/_debug/ugv/odom`` is ``/ugv/odom`` with each unmeasured (``-1``) axis set to 0, so the
3D panel can draw the x, y, yaw ellipse. The recorded ``/ugv/odom`` keeps ``-1``.
"""

from __future__ import annotations

import math
from collections import deque
from collections.abc import Callable

import numpy as np
import rclpy
from evader_description.client import Ros2ModelParamClient
from geographic_msgs.msg import GeoPointStamped
from geometry_msgs.msg import Point, Pose, PoseArray, PoseStamped
from mavros_msgs.msg import GlobalPositionTarget, RCOut
from nav_msgs.msg import Odometry, Path
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from evader_interfaces.msg import BeaconObservation
from evader_py.estimation.beacon_detector import body_in_map, quat_to_matrix, quat_xyzw
from evader_py.estimation.debug_views import Sample, Trail, drawable_covariance
from evader_py.estimation.rc_mapping import RcChannel, manual_command
from evader_py.estimation.reprojection import led_color
from evader_py.perception.model import BeaconParams
from evader_py.vehicles.rover import RoverParams
from evader_ros.mavros import wgs84_to_en
from evader_ros.models import ModelRecord
from evader_ros.qos import LATCHED

POSE_NS = "pose"
LED_NS = "leds"
ADV_BODY_NS = "adversary_body"
ADV_ARROW_NS = "adversary_heading"
ADV_TRAIL_NS = "adversary_trail"
ARROW_M = (0.45, 0.03, 0.03)
ADV_DIAMETER_M = 0.40  # adversary/model.sdf cylinder radius 0.20 m
ADV_HEIGHT_M = 0.18  # adversary/model.sdf cylinder length 0.18 m
COMMAND_ARROW_M = (0.025, 0.06, 0.08)  # shaft diameter, head diameter, head length
COMMAND_MIN_M = 0.15  # length at zero throttle, so the steering still shows
COMMAND_FULL_M = 0.50  # length at full throttle: the rover body's length
COMMAND_Z_M = 0.08  # above base_link: over the body, under the LEDs
UAV_SOURCES = {
    "autopilot": ("/uav/mavros/local_position/odom", Odometry),
    "sim": ("/sim/uav/pose", PoseStamped),
}
TARGET_DIAMETER_M = 0.4


def _rgba(bgr: tuple[int, int, int]) -> ColorRGBA:
    """OpenCV BGR (0..255) as a marker color."""
    b, g, r = bgr
    return ColorRGBA(r=r / 255.0, g=g / 255.0, b=b / 255.0, a=1.0)


def _marker(stamp: object, frame: str, ns: str, index: int, kind: int) -> Marker:
    """An ADD marker in ``frame`` with identity orientation."""
    marker = Marker()
    marker.header.stamp = stamp  # type: ignore[assignment]
    marker.header.frame_id = frame
    marker.ns = ns
    marker.id = index
    marker.type = kind
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    return marker


def _clear(stamp: object, frame: str) -> Marker:
    """Remove every marker this node has published."""
    marker = Marker()
    marker.header.stamp = stamp  # type: ignore[assignment]
    marker.header.frame_id = frame
    marker.action = Marker.DELETEALL
    return marker


def _pose(origin: np.ndarray, quat: tuple[float, float, float, float]) -> Pose:
    """A pose message from a map position and an (x, y, z, w) quaternion."""
    pose = Pose()
    pose.position = Point(x=float(origin[0]), y=float(origin[1]), z=float(origin[2]))
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = quat
    return pose


def _sample(stamp: object, pose: Pose) -> Sample:
    """A trail sample from a stamped pose."""
    p, q = pose.position, pose.orientation
    return Sample(
        Time.from_msg(stamp).nanoseconds,  # type: ignore[arg-type]
        float(p.x),
        float(p.y),
        float(p.z),
        float(q.x),
        float(q.y),
        float(q.z),
        float(q.w),
    )


class FoxgloveDebug(Node):
    """Publishes developer views of the estimate, the detector and the vehicles."""

    def __init__(self, *, tf_buffer: Buffer | None = None, **node_kwargs: object) -> None:
        """Declare parameters, subscribe to the system topics and arm the debug publishers."""
        super().__init__("foxglove_debug", **node_kwargs)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("tf_wait_s", 0.3)
        self.declare_parameter("min_step_m", 0.05)
        self.declare_parameter("max_points", 4000)
        self.declare_parameter("publish_period_s", 0.2)
        self.declare_parameter("uav_path_source", "autopilot")
        self.map = str(self.get_parameter("map_frame").value)
        self.diameter = 0.0
        self.wait_ns = int(float(self.get_parameter("tf_wait_s").value) * 1e9)
        self.step = float(self.get_parameter("min_step_m").value)
        self.cap = int(self.get_parameter("max_points").value)
        source = str(self.get_parameter("uav_path_source").value)
        if source not in UAV_SOURCES:
            raise ValueError(
                f"uav_path_source must be one of {sorted(UAV_SOURCES)}, not {source!r}"
            )

        # Trails: path publisher, trail, changed since the last publish.
        self.trails: dict[str, tuple[Trail, object, bool]] = {}
        ugv_estimate = self._trail("/_debug/ugv/path_estimate")
        self.create_subscription(
            Odometry, "/ugv/odom", self._on_ugv_odom(ugv_estimate), qos_profile_sensor_data
        )
        ugv_companion = self._trail("/_debug/ugv/path_companion")
        self.create_subscription(
            Odometry,
            "/ugv/ugv_estimator/odom",
            self._on_odom(ugv_companion),
            qos_profile_sensor_data,
        )
        ugv_ekf3 = self._trail("/_debug/ugv/path_rover_ekf3")
        self.create_subscription(
            Odometry,
            "/ugv/mavros/local_position/odom",
            self._on_odom(ugv_ekf3),
            qos_profile_sensor_data,
        )
        ugv_actual = self._trail("/_debug/ugv/path_actual")
        self.create_subscription(
            PoseStamped, "/sim/ugv/pose", self._on_pose_stamped(ugv_actual), qos_profile_sensor_data
        )
        uav_topic, uav_type = UAV_SOURCES[source]
        uav = self._trail("/_debug/uav/path")
        on_uav = self._on_odom(uav) if uav_type is Odometry else self._on_pose_stamped(uav)
        self.create_subscription(uav_type, uav_topic, on_uav, qos_profile_sensor_data)
        uav_actual = self._trail("/_debug/uav/path_actual")
        self.create_subscription(
            PoseStamped, "/sim/uav/pose", self._on_pose_stamped(uav_actual), qos_profile_sensor_data
        )
        self.create_timer(float(self.get_parameter("publish_period_s").value), self.publish_trails)

        self.ugv_odom_pub = self.create_publisher(Odometry, "/_debug/ugv/odom", 10)
        self.adv_pub = self.create_publisher(MarkerArray, "/_debug/sim/adversaries", 10)
        self._adv_trails: dict[int, Trail] = {}
        self.create_subscription(
            PoseArray, "/sim/adversaries/poses", self._on_adversaries, qos_profile_sensor_data
        )

        self._arm_command()
        self._arm_target()

        # Detector pose in the map.
        self.layout: np.ndarray | None = None
        self.record = ModelRecord(self)
        self.models = Ros2ModelParamClient(self)
        self.models.on_update("beacon", self.on_beacon)
        self.models.on_update("rover", self.on_rover)
        if tf_buffer is not None:
            self.tf = tf_buffer
            self.listener = None
        else:
            self.tf = Buffer(cache_time=Duration(seconds=10.0))
            self.listener = TransformListener(self.tf, self, spin_thread=True)
        self.markers_pub = self.create_publisher(MarkerArray, "/_debug/beacon/pose", 10)
        self.beacon_odom_pub = self.create_publisher(Odometry, "/_debug/beacon/odom", 10)
        self.create_subscription(
            BeaconObservation, "/uav/beacon/observation", self.on_obs, qos_profile_sensor_data
        )
        self.pending: deque[tuple[BeaconObservation, int]] = deque(maxlen=64)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f"foxglove_debug: /_debug topics, quad trail from {uav_topic}")

    # --- trails ---

    def _trail(self, topic: str) -> str:
        """Arm one latched path publisher; returns the key for its callbacks."""
        pub = self.create_publisher(Path, topic, LATCHED)
        self.trails[topic] = (Trail(self.step, self.cap), pub, False)
        return topic

    def _add(self, key: str, sample: Sample) -> None:
        """Append a sample to one trail and mark it for the next publish."""
        trail, pub, dirty = self.trails[key]
        if trail.add(sample):
            dirty = True
        self.trails[key] = (trail, pub, dirty)

    def _on_odom(self, key: str) -> Callable[[Odometry], None]:
        def on(msg: Odometry) -> None:
            self._add(key, _sample(msg.header.stamp, msg.pose.pose))

        return on

    def _on_ugv_odom(self, key: str) -> Callable[[Odometry], None]:
        """The estimate trail, and the same odometry with a drawable covariance."""

        def on(msg: Odometry) -> None:
            self._add(key, _sample(msg.header.stamp, msg.pose.pose))
            out = Odometry()
            out.header = msg.header
            out.child_frame_id = msg.child_frame_id
            out.pose.pose = msg.pose.pose
            out.pose.covariance = drawable_covariance(msg.pose.covariance)
            out.twist.twist = msg.twist.twist
            out.twist.covariance = drawable_covariance(msg.twist.covariance)
            self.ugv_odom_pub.publish(out)

        return on

    def _on_pose_stamped(self, key: str) -> Callable[[PoseStamped], None]:
        def on(msg: PoseStamped) -> None:
            self._add(key, _sample(msg.header.stamp, msg.pose))

        return on

    def _on_adversaries(self, msg: PoseArray) -> None:
        """Render sim adversary bodies, heading arrows, and translucent red trails."""
        if self.adv_pub.get_subscription_count() == 0:
            return
        stamp = msg.header.stamp
        markers: list[Marker] = []
        for idx, pose in enumerate(msg.poses):
            trail = self._adv_trails.setdefault(idx, Trail(self.step, self.cap))
            trail.add(_sample(stamp, pose))

            p = pose.position
            body = _marker(stamp, self.map, ADV_BODY_NS, idx, Marker.CYLINDER)
            body.pose.position = Point(
                x=float(p.x), y=float(p.y), z=float(p.z) + 0.5 * ADV_HEIGHT_M
            )
            body.pose.orientation = pose.orientation
            body.scale.x = body.scale.y = ADV_DIAMETER_M
            body.scale.z = ADV_HEIGHT_M
            body.color = ColorRGBA(r=0.85, g=0.12, b=0.12, a=0.9)
            markers.append(body)

            arrow = _marker(stamp, self.map, ADV_ARROW_NS, idx, Marker.ARROW)
            arrow.pose.position = Point(
                x=float(p.x), y=float(p.y), z=float(p.z) + ADV_HEIGHT_M + 0.02
            )
            arrow.pose.orientation = pose.orientation
            arrow.scale.x, arrow.scale.y, arrow.scale.z = ARROW_M
            arrow.color = ColorRGBA(r=1.0, g=0.25, b=0.25, a=1.0)
            markers.append(arrow)

            if len(trail.points) >= 2:
                line = _marker(stamp, self.map, ADV_TRAIL_NS, idx, Marker.LINE_STRIP)
                line.scale.x = 0.04
                line.color = ColorRGBA(r=0.85, g=0.12, b=0.12, a=0.4)
                line.points = [Point(x=s.x, y=s.y, z=s.z + 0.05) for s in trail.points]
                markers.append(line)

        if markers:
            self.adv_pub.publish(MarkerArray(markers=markers))

    def publish_trails(self) -> None:
        """Publish each trail that gained a sample since the last period."""
        for key, (trail, pub, dirty) in list(self.trails.items()):
            if not dirty:
                continue
            pub.publish(self._path(trail))  # type: ignore[attr-defined]
            self.trails[key] = (trail, pub, False)

    def _path(self, trail: Trail) -> Path:
        """The whole trail as one path in the map."""
        path = Path()
        path.header.frame_id = self.map
        path.header.stamp = Time(nanoseconds=trail.points[-1].stamp_ns).to_msg()
        for s in trail.points:
            pose = PoseStamped()
            pose.header.frame_id = self.map
            pose.header.stamp = Time(nanoseconds=s.stamp_ns).to_msg()
            pose.pose = _pose(np.array([s.x, s.y, s.z]), (s.qx, s.qy, s.qz, s.qw))
            path.poses.append(pose)
        return path

    # --- steer and throttle ---

    def _arm_command(self) -> None:
        """Read the servo channel map and draw ``/ugv/mavros/rc/out``, in every drive mode."""
        self.declare_parameter("steer_channel", Parameter.Type.INTEGER)
        self.declare_parameter("throttle_channel", Parameter.Type.INTEGER)
        self.declare_parameter("steer_rc", Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter("throttle_rc", Parameter.Type.INTEGER_ARRAY)
        self.steer_ch = int(self.get_parameter("steer_channel").value)
        self.throttle_ch = int(self.get_parameter("throttle_channel").value)
        self.steer_rc = RcChannel(*self.get_parameter("steer_rc").value)
        self.throttle_rc = RcChannel(*self.get_parameter("throttle_rc").value)
        self.max_steer_rad: float | None = None
        self.command_pub = self.create_publisher(Marker, "/_debug/ugv/command", 10)
        self.create_subscription(
            RCOut, "/ugv/mavros/rc/out", self.on_rc_out, qos_profile_sensor_data
        )

    def on_rover(self, text: str) -> None:
        """Scale the steering with this rover's limit from now on."""
        self.max_steer_rad = RoverParams.from_json(text).max_steer_rad

    def on_rc_out(self, msg: RCOut) -> None:
        """Draw the wheel direction and throttle the rover is outputting."""
        if self.max_steer_rad is None or self.command_pub.get_subscription_count() == 0:
            return
        if len(msg.channels) < max(self.steer_ch, self.throttle_ch):
            return
        steer, throttle = manual_command(
            msg.channels[self.steer_ch - 1],
            msg.channels[self.throttle_ch - 1],
            self.steer_rc,
            self.throttle_rc,
            steering_reversed_when_reversing=False,  # rc/out is already flipped
        )
        angle = steer * self.max_steer_rad
        length = COMMAND_MIN_M + (COMMAND_FULL_M - COMMAND_MIN_M) * abs(throttle)
        arrow = _marker(msg.header.stamp, "ugv/base_link", "command", 0, Marker.ARROW)
        arrow.frame_locked = True
        arrow.points = [
            Point(z=COMMAND_Z_M),
            Point(x=length * math.cos(angle), y=length * math.sin(angle), z=COMMAND_Z_M),
        ]
        arrow.scale.x, arrow.scale.y, arrow.scale.z = COMMAND_ARROW_M
        arrow.color = _rgba((51, 64, 255) if throttle < 0.0 else (77, 242, 51))
        self.command_pub.publish(arrow)

    # --- quad target ---

    def _arm_target(self) -> None:
        """Draw the target ArduCopter reports it is tracking."""
        self.origin: tuple[float, float] | None = None
        self.uav_position: Point | None = None
        self.target_pub = self.create_publisher(MarkerArray, "/_debug/uav/target", 10)
        self.create_subscription(
            GeoPointStamped, "/uav/mavros/global_position/gp_origin", self.on_origin, LATCHED
        )
        self.create_subscription(
            PoseStamped,
            "/uav/mavros/local_position/pose",
            self.on_uav_pose,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            GlobalPositionTarget,
            "/uav/mavros/setpoint_raw/target_global",
            self.on_target,
            qos_profile_sensor_data,
        )

    def on_origin(self, msg: GeoPointStamped) -> None:
        """Keep the quad's EKF origin, which is the map origin."""
        self.origin = (msg.position.latitude, msg.position.longitude)

    def on_uav_pose(self, msg: PoseStamped) -> None:
        """Keep the quad position, for the target height and the line."""
        self.uav_position = msg.pose.position

    def on_target(self, msg: GlobalPositionTarget) -> None:
        """Draw the target and the quad's distance to it. Both expire when the target stops."""
        if self.origin is None or self.uav_position is None:
            return
        x, y = wgs84_to_en(msg.latitude, msg.longitude, *self.origin)
        target = Point(x=x, y=y, z=self.uav_position.z)
        ball = _marker(msg.header.stamp, self.map, "target", 0, Marker.SPHERE)
        ball.pose.position = target
        ball.scale.x = ball.scale.y = ball.scale.z = TARGET_DIAMETER_M
        line = _marker(msg.header.stamp, self.map, "error", 0, Marker.LINE_STRIP)
        line.points = [self.uav_position, target]
        line.scale.x = 0.04
        for marker in (ball, line):
            marker.color = ColorRGBA(r=1.0, g=0.85, b=0.0, a=0.9)
            marker.lifetime = Duration(seconds=1.0).to_msg()
        self.target_pub.publish(MarkerArray(markers=[ball, line]))

    # --- detector pose ---

    def on_beacon(self, text: str) -> None:
        """Draw these LEDs from now on."""
        beacon = BeaconParams.from_json(text)
        self.record.record("beacon", beacon)
        self.layout = beacon.points
        self.diameter = 2.0 * beacon.led_radius_m

    def on_obs(self, obs: BeaconObservation) -> None:
        """Queue the observation until its camera pose arrives in TF."""
        if self.layout is None:
            return
        self.pending.append((obs, self.get_clock().now().nanoseconds + self.wait_ns))
        self.tick()

    def tick(self) -> None:
        """Publish queued observations whose camera TF has arrived, dropping expired ones."""
        if not self.pending or self.layout is None:
            return
        now_ns = self.get_clock().now().nanoseconds
        while self.pending:
            obs, deadline = self.pending[0]
            if self.publish_beacon(obs) or now_ns > deadline:
                self.pending.popleft()
                continue
            break

    def publish_beacon(self, obs: BeaconObservation) -> bool:
        """Publish the detector pose for this observation. False when the camera TF is not in yet."""
        stamp = obs.header.stamp
        if not obs.pose_valid:
            self.markers_pub.publish(MarkerArray(markers=[_clear(stamp, self.map)]))
            return True
        try:
            cam = self.tf.lookup_transform(self.map, obs.header.frame_id, Time.from_msg(stamp))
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
        quat = quat_xyzw(rotation)

        arrow = _marker(stamp, self.map, POSE_NS, 0, Marker.ARROW)
        arrow.pose = _pose(origin, quat)
        arrow.scale.x, arrow.scale.y, arrow.scale.z = ARROW_M
        arrow.color = ColorRGBA(r=1.0, g=0.0, b=1.0, a=1.0)
        markers = [arrow]
        for index, xyz in enumerate(points):
            led = _marker(stamp, self.map, LED_NS, index + 1, Marker.SPHERE)
            led.pose.position = Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))
            led.scale.x = led.scale.y = led.scale.z = self.diameter
            led.color = _rgba(led_color(index))
            markers.append(led)
        self.markers_pub.publish(MarkerArray(markers=markers))

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.map
        odom.pose.pose = _pose(origin, quat)
        odom.pose.covariance = [0.0] * 36  # the observation's pose covariance is unmeasured
        self.beacon_odom_pub.publish(odom)
        return True


def main() -> None:
    """Run the debug views until the process is interrupted."""
    rclpy.init()
    node = FoxgloveDebug()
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
