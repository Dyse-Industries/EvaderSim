#!/usr/bin/env python
"""Car estimator: the evader-py car filter, fed by beacon frames, the camera pose and the car's RC input.

Each beacon frame is paired with the camera pose at its capture stamp (tf2 interpolates
between the mavros poses). Callbacks never block: frames wait in a short queue until the
UAV pose has passed their stamp, and are dropped if it hasn't within tf_wait_s of sim time.

For each paired frame, in stamp order:
1. If there is no estimate, start from a detector pose fix (map placement) and publish;
   that start frame is not also pixel-updated (same centroids would double-count into P0).
2. Otherwise predict with the held RC command up to the frame stamp, then a pixel update
   on the centroids (ekf.pixel_draft, ekf.pixel_innovation, ekf.apply) inside gate_px.
   Quad tilt is handled directly through the full 3D camera pose from TF.
3. Publish /ugv/odom with the filter's covariance, and the TF map -> car.

Between frames a timer predicts on the same RC command at process_dt_s and publishes
odometry so the estimate coasts when detections are sparse. /ugv/track_status reports
LOCKED after a recent association, COASTING while predicting without one, and LOST after
lost_after_s without an associated frame (then the next pose fix reseeds).

Predict adds PROCESS_NOISE_STD (evader_py.estimation.ekf), a guess, so the published covariance is
the filter's as it stands, not a measured uncertainty. Height comes from the PnP range alone (baro
fusion is deferred) and goes on /ugv/track_status only.

The process command is the car's manual command: its steering and throttle RC
channels as the car's flight controller reports them on /ugv/mavros/rc/in
(RC_CHANNELS, which carries an active RC override too), converted as ArduRover's
Manual mode converts them (evader_py.estimation.rc_mapping). The RC_CHANNELS rate is the car's
SR1_RC_CHAN parameter (ugv.parm). Until the first message the command is (0, 0).
"""

import collections
import dataclasses
import math
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from builtin_interfaces.msg import Time as TimeMsg
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point, TransformStamped
from mavros_msgs.msg import RCIn
from rclpy.duration import Duration
from rclpy.exceptions import ParameterUninitializedException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformException, TransformListener

from evader_interfaces.msg import BeaconObservation, RoverReprojection, TrackStatus
from evader_msg_io import Ros2OdomPub, Ros2TrackStatusPub, YawOdom
from evader_py.estimation import ekf
from evader_py.estimation.beacon_detector import quat_to_matrix
from evader_py.estimation.car_dynamics import KINEMATIC, RK2, Model
from evader_py.estimation.defaults import bore_camera
from evader_py.estimation.rc_mapping import RcChannel, manual_command
from evader_py.estimation.reprojection import FrameReprojection, frame_reprojection
from evader_py.estimation.rover_config import (
    DESCRIPTION_PACKAGE,
    description_relpath,
    encode_record,
    resolve_rover,
    resolved_config_record,
)

POSE_NAMES = ("X", "Y", "phi", "v")


def optional_parameter(node: Node, name: str) -> object | None:
    """Value of a parameter declared with a type and no default; None when nobody set it."""
    try:
        return node.get_parameter(name).value
    except ParameterUninitializedException:
        return None


def _pair(value: object | None, name: str) -> tuple[float, float]:
    """A (u, v) pixel std pair from a parameter; (0, 0) when unset."""
    if value is None:
        return (0.0, 0.0)
    pair = [float(v) for v in value]
    if len(pair) != 2 or not all(math.isfinite(v) and v >= 0.0 for v in pair):
        raise ValueError(f"{name} must be two finite non-negative pixel stds (u, v)")
    return (pair[0], pair[1])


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


class UgvEstimator(Node):
    """ROS node that estimates the car pose in the map frame."""

    def __init__(self) -> None:  # noqa: PLR0915
        """Declare the filter parameters and the beacon, camera, and RC interfaces."""
        super().__init__("ugv_estimator")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("uav_frame", "uav/base_link")
        self.declare_parameter("car_frame", "ugv/base_link")
        self.declare_parameter("camera_info_topic", "/uav/bore_ir/camera_info")
        self.declare_parameter(
            "tf_wait_s", 0.2
        )  # sim seconds an observation may wait for the UAV pose
        self.declare_parameter(
            "lost_after_s", 0.5
        )  # drop estimate after this without an association
        # Age since last association still reported as LOCKED; after that COASTING until lost.
        self.declare_parameter("locked_hold_s", 1.5)
        self.declare_parameter("status_rate_hz", 10.0)
        self.declare_parameter("pair_rate_hz", 100.0)  # how often waiting observations are retried
        # The car's RC input: channel numbers and RCn_MIN, RCn_TRIM, RCn_MAX, RCn_DZ as set on the
        # car's flight controller. No default: the field values are unmeasured, so the field config
        # must set them. config/sim.yaml carries the sim car's (ArduRover defaults).
        self.declare_parameter("steer_channel", Parameter.Type.INTEGER)
        self.declare_parameter("throttle_channel", Parameter.Type.INTEGER)
        self.declare_parameter("steer_rc", Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter("throttle_rc", Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter("steering_reversed_when_reversing", True)  # Rover PILOT_STEER_T 0
        # Filter. No default where the value is a property of the vehicle or the camera.
        # process_dt_s: the process step (the camera frame period in the sim).
        self.declare_parameter("process_dt_s", Parameter.Type.DOUBLE)
        # Which car: a rover registry name (evader_py.estimation.defaults). It sets the LED
        # layout, the beacon frame origin height above the map's z = 0, and the car
        # coefficients. No default: the field car has no registry entry yet.
        self.declare_parameter("rover_model", Parameter.Type.STRING)
        # Optional overrides of the registry's beacon height and LED layout (same layout
        # parameter as the beacon detector; the two must agree).
        self.declare_parameter("beacon_height_m", Parameter.Type.DOUBLE)
        self.declare_parameter("led_layout_m", Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter("gate_px", 15.0)  # nearest-centroid gate; bring-up 10–15 px
        # Centroid measurement std (px) written into cam_sigma_px at start. Default tracks
        # ekf.BRINGUP_SIGMA_C_PX (group residual ~4.1 px under follow lean).
        self.declare_parameter("cam_sigma_px", ekf.BRINGUP_SIGMA_C_PX)
        # Shared camera-pose term of R, (u, v) px: base + per radian of quad tilt
        # (ekf_measurement.camera_pose_sigma). No default: a property of the quad's attitude
        # estimate. Unset leaves R diagonal (cam_sigma_px alone).
        self.declare_parameter("cam_pose_sigma_px", Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter("cam_pose_sigma_per_rad_px", Parameter.Type.DOUBLE_ARRAY)
        # Start std of X, Y (m), phi (rad), v (m/s). Guesses; the other states start exact.
        self.declare_parameter("initial_std", [0.05, 0.05, 0.02, 0.5])
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.steer_ch, self.throttle_ch = p("steer_channel"), p("throttle_channel")
        self.steer_rc, self.throttle_rc = RcChannel(*p("steer_rc")), RcChannel(*p("throttle_rc"))
        self.reverse_steer = p("steering_reversed_when_reversing")
        self.map, self.uav, self.car = p("map_frame"), p("uav_frame"), p("car_frame")
        self.tf_wait_ns = int(p("tf_wait_s") * 1e9)
        self.lost_after_ns = int(p("lost_after_s") * 1e9)
        self.locked_hold_ns = int(p("locked_hold_s") * 1e9)
        rover = resolve_rover(
            p("rover_model"),
            description=installed_description(p("rover_model")),
            led_layout_m=optional_parameter(self, "led_layout_m"),
            beacon_height_m=optional_parameter(self, "beacon_height_m"),
        )
        self.beacon_height = rover.beacon_height_m
        self.layout = rover.led_layout_body
        self.gate_px = p("gate_px")
        self.cam_sigma_px = float(p("cam_sigma_px"))
        if not math.isfinite(self.cam_sigma_px) or self.cam_sigma_px <= 0.0:
            raise ValueError("cam_sigma_px must be a positive finite centroid std, in pixels")
        self.cam_pose_sigma = (
            _pair(optional_parameter(self, "cam_pose_sigma_px"), "cam_pose_sigma_px"),
            _pair(
                optional_parameter(self, "cam_pose_sigma_per_rad_px"), "cam_pose_sigma_per_rad_px"
            ),
        )
        self.initial_std = np.array(p("initial_std"), dtype=np.float64)
        self.process = Model(rover.parameters, p("process_dt_s"), KINEMATIC, RK2)
        # Latched once, so every bag records the car, layout and beacon height this filter ran.
        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.config_pub = self.create_publisher(String, "~/resolved_config", latched)
        record = resolved_config_record(
            rover, node=self.get_fully_qualified_name(), process_dt_s=self.process.dt
        )
        self.config_pub.publish(String(data=encode_record(record)))
        self.dt_ns = round(self.process.dt * 1e9)
        self.tf = Buffer(cache_time=Duration(seconds=10.0))
        self.listener = TransformListener(self.tf, self, spin_thread=True)
        self.odom = Ros2OdomPub(
            self, "/ugv/odom", frame_id=self.map, child_frame_id=self.car, broadcast_tf=True
        )
        self.status = Ros2TrackStatusPub(self, "/ugv/track_status", frame_id=self.map)
        self.reprojection_pub = self.create_publisher(RoverReprojection, "~/reprojection", 10)
        self.create_subscription(BeaconObservation, "/uav/beacon/observation", self.on_obs, 10)
        self.create_subscription(CameraInfo, p("camera_info_topic"), self.on_info, 10)
        self.create_subscription(RCIn, "/ugv/mavros/rc/in", self.on_rc, 10)
        self.command = (0.0, 0.0)  # (steer, throttle) for predict; held between RC messages
        self.create_timer(1.0 / p("pair_rate_hz"), self.pair)
        self.create_timer(self.process.dt, self.on_predict_timer)
        self.create_timer(1.0 / p("status_rate_hz"), self.publish_status)
        self.geometry = None  # bore camera intrinsics, from CameraInfo
        self.estimate = None  # ekf.Estimate, None until a pose fix starts the filter
        self.t_ns = 0  # filter time, ns of sim time
        self.waiting = collections.deque(maxlen=64)
        self.last_fix = None  # rclpy Time of the last start or associated frame
        self.height = math.nan  # UAV height above the beacon plane at the last pose fix
        self._last_diag_ns = 0
        self.diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.unpaired = 0
        self._tf_ready = False  # True after the first successful map -> uav lookup
        self._tf_wait_logged = False
        self._first_rc = False
        self._first_obs = False
        self.get_logger().info(
            f"process_dt_s={p('process_dt_s')} lost_after_s={p('lost_after_s')} "
            f"locked_hold_s={p('locked_hold_s')} gate_px={p('gate_px')} "
            f"cam_sigma_px={self.cam_sigma_px:g} cam_pose_sigma_px={self.cam_pose_sigma[0]} "
            f"+ {self.cam_pose_sigma[1]}/rad tilt "
            f"rover_model={rover.model} beacon_height_m={self.beacon_height} "
            f"(from {rover.beacon_height_source}) led_layout_m from {rover.layout_source}"
        )

    def on_rc(self, msg: RCIn) -> None:
        """Store the manual steer and throttle command from the car's RC input."""
        n = max(self.steer_ch, self.throttle_ch)
        if len(msg.channels) < n:
            return
        self.command = manual_command(
            msg.channels[self.steer_ch - 1],
            msg.channels[self.throttle_ch - 1],
            self.steer_rc,
            self.throttle_rc,
            self.reverse_steer,
        )
        if not self._first_rc:
            self._first_rc = True
            self.get_logger().info("first RC input")

    def on_info(self, msg: CameraInfo) -> None:
        """Record the bore camera intrinsics from the first camera info message."""
        k = msg.k
        if self.geometry is not None:
            return
        if abs(k[0] - k[4]) > 1e-6 * k[0]:
            self.get_logger().error(
                f"camera fx {k[0]} != fy {k[4]}; the filter's camera has one focal length"
            )
        # Only the intrinsics are used: the camera pose comes from TF. Distortion comes from the
        # filter state (ekf.geometry_for), which starts at zero.
        self.geometry = dataclasses.replace(
            bore_camera(),
            width=msg.width,
            height=msg.height,
            f_px=k[0],
            cx=k[2],
            cy=k[5],
            dist=None,
            source=f"CameraInfo {msg.header.frame_id}",
        )
        self.get_logger().info(f"camera_info {msg.width}x{msg.height} f_px={k[0]:.1f}")

    def on_obs(self, obs: BeaconObservation) -> None:
        """Queue one beacon observation for pairing with the UAV pose."""
        if not self._first_obs:
            self._first_obs = True
            self.get_logger().info("first beacon observation")
        self.waiting.append(obs)

    def pair(self) -> None:
        """Run the filter on every waiting frame whose UAV pose has arrived; drop stale ones."""
        now_ns = self.get_clock().now().nanoseconds
        while self.waiting:
            obs = self.waiting[0]
            stamp = Time.from_msg(obs.header.stamp)
            try:
                cam = self.tf.lookup_transform(self.map, obs.header.frame_id, stamp)
                uav = self.tf.lookup_transform(self.map, self.uav, stamp)
            except TransformException as e:
                if now_ns - stamp.nanoseconds <= self.tf_wait_ns:
                    return  # pose not there yet; try again next tick
                self.waiting.popleft()
                self.unpaired += 1
                if not self._tf_ready:
                    if not self._tf_wait_logged:
                        self._tf_wait_logged = True
                        self.get_logger().info(f"waiting for UAV TF {self.map} -> {self.uav}")
                    continue
                self.get_logger().warn(
                    f"no UAV pose at the frame stamp ({self.unpaired} so far): {e}",
                    throttle_duration_sec=5.0,
                )
                self.get_logger().debug(
                    f"unpaired={self.unpaired} waiting={len(self.waiting)}",
                    throttle_duration_sec=5.0,
                )
                continue
            if not self._tf_ready:
                self._tf_ready = True
                self.get_logger().info(f"first TF {self.map} -> {self.uav}")
            self.waiting.popleft()
            self.on_frame(obs, stamp, cam, uav)

    def on_predict_timer(self) -> None:
        """Coast on the held RC command between beacon frames and publish odometry."""
        if self.estimate is None:
            return
        now = self.get_clock().now()
        if self._lose_if_stale(now.nanoseconds):
            return
        predicted = self._predict_to(now.nanoseconds)
        if predicted is None:
            return
        est, _ = predicted
        self.publish(now.to_msg(), est)

    def on_frame(
        self, obs: BeaconObservation, stamp: Time, cam: TransformStamped, uav: TransformStamped
    ) -> None:
        """Predict to the frame stamp on RC, then update from beacon centroids."""
        r, t = cam.transform.rotation, cam.transform.translation
        R_mc = quat_to_matrix(r.x, r.y, r.z, r.w)  # optical -> map
        t_mc = np.array([t.x, t.y, t.z])  # optical center in the map
        fix = self.pose_fix(obs, R_mc, t_mc) if obs.pose_valid else None
        if fix is not None:
            self.height = float(uav.transform.translation.z - fix[2])
        t_ns = stamp.nanoseconds
        if self._lose_if_stale(t_ns):
            pass
        if self.estimate is None:
            if fix is None or self.geometry is None:
                return
            self.start(fix, t_ns)
            self.last_fix = stamp
            self.get_logger().info(
                f"filter started from a pose fix at x={fix[0]:.2f} y={fix[1]:.2f} yaw={fix[3]:.2f}"
            )
            self.publish(obs.header.stamp)
            return  # start frame is not also pixel-updated (same centroids)
        if self._advance_to(t_ns) < 0:
            return  # older than the filter; frames arrive in stamp order, so this is a repeat
        if self.geometry is None:
            self.publish(obs.header.stamp)
            return
        draft = ekf.pixel_draft(
            self.estimate,
            self.layout,
            t_mc,
            R_mc,
            self.geometry,
            self.beacon_height,
            *self.cam_pose_sigma,
        )
        innov = None
        if len(obs.centroids_px):
            centroids = np.array([[c.x, c.y] for c in obs.centroids_px], dtype=float)
            led_ids = [int(i) for i in obs.led_ids] if len(obs.led_ids) else None
            innov = ekf.pixel_innovation(
                self.estimate, centroids, draft, self.gate_px, led_ids=led_ids
            )
            if innov is not None:
                self.estimate = ekf.apply(self.estimate, innov)
                self.last_fix = stamp
        self.publish(obs.header.stamp)
        self.publish_reprojection(
            obs.header,
            frame_reprojection(
                self.estimate,
                draft,
                innov,
                self.layout,
                t_mc,
                R_mc,
                self.geometry,
                fix[2] if fix is not None else self.beacon_height,
            ),
        )

    def publish_reprojection(self, header: Header, frame: FrameReprojection) -> None:
        """Publish the estimate reprojected into this bore frame (the debug view draws it)."""
        msg = RoverReprojection(header=header, updated=frame.updated)
        msg.x_m, msg.y_m, msg.yaw_rad = frame.pose_xy_yaw
        msg.led_ids = [int(i) for i in frame.led_ids]
        msg.reprojected_px = [
            Point(x=float(u), y=float(v), z=float(d))
            for (u, v), d in zip(frame.reprojected_px, frame.depth_m, strict=True)
        ]
        msg.matched_led_ids = [int(i) for i in frame.matched_led_ids]
        msg.predicted_px = [Point(x=float(u), y=float(v)) for u, v in frame.predicted_px]
        msg.centroids_px = [Point(x=float(u), y=float(v)) for u, v in frame.centroids_px]
        msg.rms_residual_px = frame.rms_residual_px
        self.reprojection_pub.publish(msg)

    def _lose_if_stale(self, t_ns: int) -> bool:
        """Clear the estimate after lost_after_s without an association. True when cleared."""
        if self.estimate is None or self.last_fix is None:
            return False
        if t_ns - self.last_fix.nanoseconds <= self.lost_after_ns:
            return False
        self.estimate = None
        self.get_logger().warn(
            "track lost: no associated frame within lost_after_s; restarting from the next pose fix"
        )
        return True

    def _predict_to(self, t_ns: int) -> tuple[ekf.Estimate, int] | None:
        """Predict on the held RC command up to ``t_ns`` without mutating filter state."""
        if self.estimate is None:
            return None
        steps = round((t_ns - self.t_ns) / self.dt_ns)
        if steps < 0:
            return None
        est = self.estimate
        for _ in range(steps):
            est = ekf.predict(est, self.command, self.process)
        return est, steps

    def _advance_to(self, t_ns: int) -> int:
        """Predict on the held RC command up to ``t_ns``. Returns steps, or -1 if stale."""
        if self.estimate is None:
            return 0
        predicted = self._predict_to(t_ns)
        if predicted is None:
            return -1
        self.estimate, steps = predicted
        self.t_ns = t_ns
        return steps

    @staticmethod
    def pose_fix(
        obs: BeaconObservation, R_mc: np.ndarray, t_mc: np.ndarray
    ) -> tuple[float, float, float, float]:
        """Detector pose in the map: (x, y, z, yaw), yaw ENU from east toward north."""
        o = obs.pose.pose
        R_cb = quat_to_matrix(o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w)
        p_map = R_mc @ np.array([o.position.x, o.position.y, o.position.z]) + t_mc
        x_axis = R_mc @ R_cb[:, 0]
        return float(p_map[0]), float(p_map[1]), float(p_map[2]), math.atan2(x_axis[1], x_axis[0])

    def start(self, fix: tuple[float, float, float, float], t_ns: int) -> None:
        """Start the filter from a detector pose fix."""
        x, y, _, yaw = fix
        state = self.process.initial(preload=self.command, X=x, Y=y, phi=yaw)
        std = np.zeros(self.process.n)
        for name, s in zip(POSE_NAMES, self.initial_std, strict=False):
            std[self.process.names.index(name)] = s
        estimate = ekf.with_calibration(ekf.Estimate(state.names, state.values, np.diag(std**2)))
        mean = estimate.mean.copy()
        mean[estimate.index("cam_sigma_px")] = self.cam_sigma_px
        self.estimate = ekf.Estimate(estimate.names, mean, estimate.covariance)
        self.t_ns = t_ns

    def publish(self, stamp: TimeMsg, estimate: ekf.Estimate | None = None) -> None:
        """Publish the car odometry and the map-to-car transform."""
        e = self.estimate if estimate is None else estimate
        i = [e.index(n) for n in POSE_NAMES]
        X, Y, phi, v = (float(a) for a in e.mean[i])
        P = e.covariance[np.ix_(i, i)]
        # Pose cov over (x, y, yaw); twist forward speed. Other axes are not estimated.
        self.odom.publish(
            stamp,
            YawOdom(
                x=X,
                y=Y,
                z=self.beacon_height,
                yaw=phi,
                pose_cov_xy_yaw=P[np.ix_([0, 1, 2], [0, 1, 2])],
                vx=v,
                vx_var=float(P[3, 3]),
            ),
        )

    def publish_status(self) -> None:
        """Publish ACQUIRING / LOCKED / COASTING / LOST and the height above the beacon."""
        now = self.get_clock().now()
        if self.estimate is not None:
            self._lose_if_stale(now.nanoseconds)
        age_msg = None
        if self.estimate is None:
            state = TrackStatus.ACQUIRING if self.last_fix is None else TrackStatus.LOST
            if self.last_fix is not None:
                age_msg = (now - self.last_fix).to_msg()
        else:
            age = now - self.last_fix
            age_msg = age.to_msg()
            state = (
                TrackStatus.LOCKED
                if age.nanoseconds <= self.locked_hold_ns
                else TrackStatus.COASTING
            )
        self.status.publish(
            now.to_msg(),
            state=state,
            time_since_fix=age_msg,
            height_above_beacon_m=self.height,
            height_variance_m2=-1.0,  # unmeasured
        )
        if now.nanoseconds - self._last_diag_ns >= 1_000_000_000:
            self._last_diag_ns = now.nanoseconds
            state_names = {
                TrackStatus.ACQUIRING: "ACQUIRING",
                TrackStatus.LOCKED: "LOCKED",
                TrackStatus.COASTING: "COASTING",
                TrackStatus.LOST: "LOST",
            }
            if self.geometry is None:
                level, msg = DiagnosticStatus.WARN, "waiting for camera_info"
            elif state == TrackStatus.LOCKED:
                level, msg = DiagnosticStatus.OK, "LOCKED"
            elif state == TrackStatus.LOST:
                level, msg = DiagnosticStatus.ERROR, "LOST"
            else:
                level, msg = DiagnosticStatus.WARN, state_names.get(state, str(state))
            diag = DiagnosticStatus(
                level=level,
                name="ugv_estimator: track_status",
                message=msg,
                hardware_id="ugv",
                values=[
                    KeyValue(key="state", value=state_names.get(state, str(state))),
                    KeyValue(
                        key="camera_info", value="ok" if self.geometry is not None else "missing"
                    ),
                    KeyValue(key="height_above_beacon_m", value=f"{self.height:.2f}"),
                ],
            )
            self.diag_pub.publish(DiagnosticArray(header=Header(stamp=now.to_msg()), status=[diag]))


def main() -> None:
    """Run the car estimator until the process is interrupted."""
    rclpy.init()
    node = UgvEstimator()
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
