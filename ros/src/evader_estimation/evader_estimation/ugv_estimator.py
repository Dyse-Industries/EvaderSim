#!/usr/bin/env python
"""Rover estimator: the evader-py rover filter, fed by beacon frames, the camera pose and the rover's RC input.

Each beacon frame is paired with the camera pose at its capture stamp (tf2 interpolates
between the mavros poses). Callbacks never block: frames wait in a short queue until the
UAV pose has passed their stamp, and are dropped if it hasn't within tf_wait_s of sim time.

For each paired frame, in stamp order:
1. If there is no estimate, start from a detector pose fix (map placement) and publish;
   that start frame is not also pixel-updated (same centroids would double-count into P0).
2. Otherwise predict with the held RC command up to the frame stamp, then a pixel update
   on the centroids (ekf.pixel_draft, ekf.pixel_innovation, ekf.apply) inside gate_px.
   Quad tilt is handled directly through the full 3D camera pose from TF.
3. Publish /ugv/odom with the filter's covariance, and the TF map -> rover.

Between frames a timer predicts on the same RC command at process_dt_s and publishes
odometry so the estimate coasts when detections are sparse. /ugv/track_status reports
LOCKED after a recent association, COASTING while predicting without one, and LOST after
lost_after_s without an associated frame (then the next pose fix reseeds).

The track lifecycle (start, predict to the frame stamp, pixel update, LOCKED / COASTING / LOST)
is evader_py.estimation.track.RoverTrack; this node feeds it and publishes what it holds.

Predict adds PROCESS_NOISE_STD (evader_py.estimation.ekf), a guess, so the published covariance is
the filter's as it stands, not a measured uncertainty. Height comes from the PnP range alone (baro
fusion is deferred) and goes on /ugv/track_status only.

The process command is the rover's manual command: its steering and throttle RC
channels as the rover's flight controller reports them on /ugv/mavros/rc/in
(RC_CHANNELS, which carries an active RC override too), converted as ArduRover's
Manual mode converts them (evader_py.estimation.rc_mapping). The RC_CHANNELS rate is the rover's
SR1_RC_CHAN parameter (ugv.parm). Until the first message the command is (0, 0).
"""

import math
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from builtin_interfaces.msg import Time as TimeMsg
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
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

from evader_estimation.input_diagnostics import (
    RateTracker,
    diagnostic_hardware_id,
    make_diagnostic,
    publish_diagnostics,
)
from evader_interfaces.msg import BeaconObservation, RoverReprojection, TrackStatus
from evader_msg_io import Ros2OdomPub, Ros2TrackStatusPub, YawOdom
from evader_py.estimation import ekf
from evader_py.estimation.beacon_detector import quat_to_matrix
from evader_py.estimation.car_dynamics import KINEMATIC, RK2, Model
from evader_py.estimation.defaults import BoreCamera
from evader_py.estimation.rc_mapping import RcChannel, manual_command
from evader_py.estimation.reprojection import FrameReprojection, frame_reprojection
from evader_py.estimation.rover_config import (
    DESCRIPTION_PACKAGE,
    description_relpath,
    encode_record,
    resolve_rover,
    resolved_config_record,
)
from evader_py.estimation.track import (
    POSE_NAMES,
    RoverTrack,
    TrackConfig,
    TrackState,
    pose_fix,
)

# TrackStatus message constant of each track state.
STATUS_OF = {
    TrackState.ACQUIRING: TrackStatus.ACQUIRING,
    TrackState.LOCKED: TrackStatus.LOCKED,
    TrackState.COASTING: TrackStatus.COASTING,
    TrackState.LOST: TrackStatus.LOST,
}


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


def _rate_text(rate_hz: float) -> str:
    """Rate for a diagnostic value. Infinite when two arrivals share a stamp."""
    return "inf" if math.isinf(rate_hz) else f"{rate_hz:.1f}"


def _age_text(age_s: float | None) -> str:
    """Age for a diagnostic value. A dash before the first arrival."""
    return "-" if age_s is None else f"{age_s:.2f}"


def _diag_level(
    rate_hz: float,
    age_s: float | None,
    min_hz: float,
    stall_s: float,
    *,
    error_on_stall: bool,
) -> tuple[int, str]:
    """STALE before the first arrival, ERROR or WARN after a stall, WARN when slow."""
    if age_s is None:
        return DiagnosticStatus.STALE, "unavailable"
    if age_s > stall_s:
        level = DiagnosticStatus.ERROR if error_on_stall else DiagnosticStatus.WARN
        return level, f"stalled {age_s:.2f} s"
    if rate_hz < min_hz:
        return DiagnosticStatus.WARN, f"slow {rate_hz:.1f} Hz"
    return DiagnosticStatus.OK, "ok"


class UgvEstimator(Node):
    """ROS node that estimates the rover pose in the map frame."""

    def _declare_parameters(self) -> None:
        """Declare the filter parameters."""
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("uav_frame", "uav/base_link")
        self.declare_parameter("ugv_frame", "ugv/base_link")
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
        # The rover's RC input: channel numbers and RCn_MIN, RCn_TRIM, RCn_MAX, RCn_DZ as set on the
        # rover's flight controller. No default: the field values are unmeasured, so the field config
        # must set them. config/companion.yaml carries the sim rover's (ArduRover defaults).
        self.declare_parameter("steer_channel", Parameter.Type.INTEGER)
        self.declare_parameter("throttle_channel", Parameter.Type.INTEGER)
        self.declare_parameter("steer_rc", Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter("throttle_rc", Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter("steering_reversed_when_reversing", True)  # Rover PILOT_STEER_T 0
        # Filter. No default where the value is a property of the vehicle or the camera.
        # process_dt_s: the process step (the camera frame period in the sim).
        self.declare_parameter("process_dt_s", Parameter.Type.DOUBLE)
        # Which rover: a rover registry name (evader_py.estimation.defaults). It sets the LED
        # layout, the beacon frame origin height above the map's z = 0, and the rover
        # coefficients. No default: the field rover has no registry entry yet.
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

    def __init__(self) -> None:
        """Declare the filter parameters and the beacon, camera, and RC interfaces."""
        super().__init__("ugv_estimator")
        self._declare_parameters()
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.steer_ch, self.throttle_ch = p("steer_channel"), p("throttle_channel")
        self.steer_rc, self.throttle_rc = RcChannel(*p("steer_rc")), RcChannel(*p("throttle_rc"))
        self.reverse_steer = p("steering_reversed_when_reversing")
        self.map, self.uav, self.ugv = p("map_frame"), p("uav_frame"), p("ugv_frame")
        self.tf_wait_ns = int(p("tf_wait_s") * 1e9)
        rover = resolve_rover(
            p("rover_model"),
            description=installed_description(p("rover_model")),
            led_layout_m=optional_parameter(self, "led_layout_m"),
            beacon_height_m=optional_parameter(self, "beacon_height_m"),
        )
        self.beacon_height = rover.beacon_height_m
        self.layout = rover.led_layout_body
        cam_pose_sigma = (
            _pair(optional_parameter(self, "cam_pose_sigma_px"), "cam_pose_sigma_px"),
            _pair(
                optional_parameter(self, "cam_pose_sigma_per_rad_px"), "cam_pose_sigma_per_rad_px"
            ),
        )
        self.process = Model(rover.parameters, p("process_dt_s"), KINEMATIC, RK2)
        self.track = RoverTrack(
            self.process,
            TrackConfig(
                layout_body=self.layout,
                beacon_height_m=self.beacon_height,
                gate_px=float(p("gate_px")),
                cam_sigma_px=float(p("cam_sigma_px")),
                initial_std=tuple(float(v) for v in p("initial_std")),
                lost_after_s=float(p("lost_after_s")),
                locked_hold_s=float(p("locked_hold_s")),
                camera_pose_sigma_px=cam_pose_sigma[0],
                camera_pose_sigma_per_rad_px=cam_pose_sigma[1],
            ),
        )
        # Latched once, so every bag records the rover, layout and beacon height this filter ran.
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
        self.tf = Buffer(cache_time=Duration(seconds=10.0))
        self.listener = TransformListener(self.tf, self, spin_thread=True)
        self.odom = Ros2OdomPub(
            self, "/ugv/odom", frame_id=self.map, child_frame_id=self.ugv, broadcast_tf=True
        )
        self.status = Ros2TrackStatusPub(self, "/ugv/track_status", frame_id=self.map)
        self.reprojection_pub = self.create_publisher(RoverReprojection, "~/reprojection", 10)
        self.create_subscription(BeaconObservation, "/uav/beacon/observation", self.on_obs, 10)
        self.create_subscription(CameraInfo, p("camera_info_topic"), self.on_info, 10)
        self.create_subscription(RCIn, "/ugv/mavros/rc/in", self.on_rc, 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.command_rate = RateTracker()
        self.obs_rate = RateTracker()
        self.track_rate = RateTracker()
        self.tf_rate = RateTracker()
        self._tf_miss = ""
        self._camera_frame = ""
        self.command_min_hz = 10.0  # half of SR1_RC_CHAN 20
        self.frame_min_hz = 0.5 / self.process.dt
        self.status_hz = float(p("status_rate_hz"))
        self.create_timer(self.process.dt, self.on_predict_timer)
        self.create_timer(1.0 / self.status_hz, self.publish_status)
        self.create_timer(1.0, self.publish_diagnostics)
        self.rover_command = (0.0, 0.0)  # (steer, throttle) for predict; held between RC messages
        self.bore_cam_geometry = None  # bore camera intrinsics, from CameraInfo
        self.height = math.nan  # UAV height above the beacon plane at the last pose fix
        self.waiting: deque[BeaconObservation] = deque(maxlen=64)
        self.create_timer(1.0 / p("pair_rate_hz"), self.pair)

    def on_rc(self, msg: RCIn) -> None:
        """Store the manual steer and throttle command from the rover's RC input."""
        n = max(self.steer_ch, self.throttle_ch)
        if len(msg.channels) < n:
            return
        self.rover_command = manual_command(
            msg.channels[self.steer_ch - 1],
            msg.channels[self.throttle_ch - 1],
            self.steer_rc,
            self.throttle_rc,
            self.reverse_steer,
        )
        self.command_rate.tick(self.get_clock().now().nanoseconds)

    def on_info(self, msg: CameraInfo) -> None:
        """Record the bore camera intrinsics from the first camera info message.

        This callback only does anything once, then skips... it should be a one-shot callback.
        """
        k = msg.k
        if self.bore_cam_geometry is not None:
            return

        # Only the intrinsics are used: the camera pose comes from TF. Distortion comes from the
        # filter state (ekf.geometry_for), which starts at zero.
        self.bore_cam_geometry = BoreCamera(
            width=int(msg.width),
            height=int(msg.height),
            f_px=float(k[0]),
            cx=float(k[2]),
            cy=float(k[5]),
            source=f"CameraInfo {msg.header.frame_id}",
        )

    def on_obs(self, obs: BeaconObservation) -> None:
        """Hold the frame until its camera pose and quad pose are in TF."""
        self._camera_frame = obs.header.frame_id
        self.obs_rate.tick(self.get_clock().now().nanoseconds)
        self.waiting.append(obs)

    def pair(self) -> None:
        """Look up waiting frames. Drop a frame that is still unpaired after tf_wait_s."""
        now_ns = self.get_clock().now().nanoseconds
        while self.waiting:
            obs = self.waiting[0]
            stamp = Time.from_msg(obs.header.stamp)
            try:
                cam = self.tf.lookup_transform(self.map, obs.header.frame_id, stamp)
                uav = self.tf.lookup_transform(self.map, self.uav, stamp)
            except TransformException as e:
                if now_ns - stamp.nanoseconds <= self.tf_wait_ns:
                    return
                self._tf_miss = str(e)
                self.waiting.popleft()
                continue
            self._tf_miss = ""
            self.tf_rate.tick(now_ns)
            self.waiting.popleft()
            self.on_frame(obs, stamp, cam, uav)

    def on_predict_timer(self) -> None:
        """Coast on the held RC command between beacon frames and publish odometry."""
        now = self.get_clock().now()
        self.track.check_lost(now.nanoseconds)
        estimate = self.track.predicted(now.nanoseconds, self.rover_command)
        if estimate is not None:
            self.publish(now.to_msg(), estimate)

    def on_frame(
        self, obs: BeaconObservation, stamp: Time, cam: TransformStamped, uav: TransformStamped
    ) -> None:
        """Run one paired beacon frame through the track and publish the result."""
        if self.bore_cam_geometry is None:
            return

        r, t = cam.transform.rotation, cam.transform.translation
        R_mc = quat_to_matrix(r.x, r.y, r.z, r.w)  # optical -> map
        t_mc = np.array([t.x, t.y, t.z])  # optical center in the map
        fix = None
        if obs.pose_valid:
            o = obs.pose.pose
            fix = pose_fix(
                (o.position.x, o.position.y, o.position.z),
                (o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w),
                R_mc,
                t_mc,
            )
            t_map = R_mc @ np.array([o.position.x, o.position.y, o.position.z])
            self.height = float(-t_map[2])

        result = self.track.frame(
            stamp.nanoseconds,
            self.rover_command,
            fix,
            np.array([[c.x, c.y] for c in obs.centroids_px], dtype=float).reshape(-1, 2),
            list(obs.led_ids),
            t_mc,
            R_mc,
            self.bore_cam_geometry,
        )

        if result is None:
            return
        if result.lost:  # older than the filter; frames arrive in stamp order, so this is a repeat
            self._log_lost()

        if self.track.estimate is not None:
            self.publish(obs.header.stamp, self.track.estimate)
            self.publish_reprojection(
                obs.header,
                frame_reprojection(
                    self.track.estimate,
                    result.draft,
                    result.innovation,
                    self.layout,
                    t_mc,
                    R_mc,
                    self.bore_cam_geometry,
                    self.beacon_height,
                ),
            )

    def publish_diagnostics(self) -> None:
        """Publish command, observation, TF, and track-status rates as one array."""
        now = self.get_clock().now()
        now_ns = now.nanoseconds
        publish_diagnostics(
            self.diag_pub,
            now.to_msg(),
            [
                self._stream_status(
                    now_ns,
                    "command",
                    self.command_rate,
                    min_hz=self.command_min_hz,
                    stall_s=1.0,
                    error_on_stall=True,
                    topic="/ugv/mavros/rc/in",
                ),
                self._stream_status(
                    now_ns,
                    "obs",
                    self.obs_rate,
                    min_hz=self.frame_min_hz,
                    stall_s=1.0,
                    error_on_stall=False,
                    topic="/uav/beacon/observation",
                ),
                self._stream_status(
                    now_ns,
                    "tf",
                    self.tf_rate,
                    min_hz=self.frame_min_hz,
                    stall_s=0.5,
                    error_on_stall=True,
                    miss=self._tf_miss,
                    camera_frame=self._camera_frame,
                    uav_frame=self.uav,
                ),
                self._track_status(now_ns),
            ],
        )

    def _track_status(self, now_ns: int) -> DiagnosticStatus:
        """Track diagnostic: combines stream health with actual TrackState."""
        rate = self.track_rate.rate_hz(now_ns)
        age = self.track_rate.age_s(now_ns)
        stream_level, stream_msg = _diag_level(
            rate, age, 0.5 * self.status_hz, 1.0, error_on_stall=True
        )
        state = self.track.state(now_ns)
        if state == TrackState.LOCKED:
            state_level = DiagnosticStatus.OK
        elif state in (TrackState.ACQUIRING, TrackState.COASTING):
            state_level = DiagnosticStatus.WARN
        else:
            state_level = DiagnosticStatus.ERROR
        if stream_level != DiagnosticStatus.OK:
            level = max(stream_level, state_level)
            message = f"{state.name}; {stream_msg}"
        else:
            level = state_level
            message = state.name
        return make_diagnostic(
            self.get_fully_qualified_name(),
            "track",
            diagnostic_hardware_id(self.get_namespace(), self.get_name()),
            level,
            message,
            rate_hz=_rate_text(rate),
            age_s=_age_text(age),
            topic="/ugv/track_status",
            state=state.name,
        )

    def _stream_status(
        self,
        now_ns: int,
        name: str,
        tracker: RateTracker,
        *,
        min_hz: float,
        stall_s: float,
        error_on_stall: bool,
        miss: str = "",
        **values: object,
    ) -> DiagnosticStatus:
        """One stream status from its tracker."""
        rate = tracker.rate_hz(now_ns)
        age = tracker.age_s(now_ns)
        level, message = _diag_level(rate, age, min_hz, stall_s, error_on_stall=error_on_stall)
        if miss and level != DiagnosticStatus.OK:
            message = f"{message}; {miss}"
        return make_diagnostic(
            self.get_fully_qualified_name(),
            name,
            diagnostic_hardware_id(self.get_namespace(), self.get_name()),
            level,
            message,
            rate_hz=_rate_text(rate),
            age_s=_age_text(age),
            **values,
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

    def publish(self, stamp: TimeMsg, e: ekf.Estimate) -> None:
        """Publish the rover odometry and the map-to-rover transform."""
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
        self.track_rate.tick(now.nanoseconds)
        self.track.check_lost(now.nanoseconds)
        track_state = self.track.state(now.nanoseconds)
        state = STATUS_OF[track_state]
        last_fix_ns = self.track.last_fix_ns
        age_msg = None
        if last_fix_ns is not None:
            age_msg = Duration(nanoseconds=now.nanoseconds - last_fix_ns).to_msg()
        self.status.publish(
            now.to_msg(),
            state=state,
            time_since_fix=age_msg,
            height_above_beacon_m=self.height,
            height_variance_m2=-1.0,  # unmeasured
        )


def main() -> None:
    """Run the rover estimator until the process is interrupted."""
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
