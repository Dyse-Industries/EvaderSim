#!/usr/bin/env python
"""Rover estimator: the evader-py rover filter, fed by beacon frames, the camera pose and the rover's RC input.

Each beacon frame is paired with the camera pose at its capture stamp (tf2 interpolates
between the mavros poses). Callbacks never block: frames wait in a short queue until the
UAV pose has passed their stamp, and are dropped if it hasn't within tf_wait_s of sim time.

For each paired frame with a valid detector pose, in stamp order:
1. Map the detector pose through the camera pose into a 6DoF fix [x, y, z, roll, pitch, yaw].
2. With no estimate, after lost_after_s without an accepted fix, or when every fix has been
   rejected for locked_hold_s, reset the RoverEkf (evader_py.estimation.rover_ekf) from the
   fix with roll and pitch zeroed.
3. Otherwise move the filter to the frame stamp and apply the pose update there. A fix whose
   NIS exceeds ekf.nis_gate is rejected and leaves the estimate unchanged.
4. Publish ~/ekf_debug and ~/reprojection at the frame stamp.

A timer predicts the filter every process_dt_s on the RC command held over that step and
publishes /ugv/odom, the TF map -> rover and ~/ekf_debug. Each step is kept for history_s. A
frame older than the latest step rewinds to the last step before its stamp, is predicted to
its stamp on the command of the step that spans it, is updated, and the later steps are
re-predicted on their own commands. A frame older than the history is dropped.
/ugv/track_status reports ACQUIRING before the first fix, LOCKED within locked_hold_s of an
accepted fix, COASTING after that, and LOST after lost_after_s.

Process and measurement noise are the ekf.* parameters (EkfNoiseParams), so the published
covariance is the filter's as configured, not a measured uncertainty. Height above the beacon
comes from the PnP range alone and goes on /ugv/track_status only.

The process command is the rover's manual command: its steering and throttle RC
channels as the rover's flight controller reports them on /ugv/mavros/rc/in
(RC_CHANNELS, which carries an active RC override too), converted as ArduRover's
Manual mode converts them (evader_py.estimation.rc_mapping). The RC_CHANNELS rate is the rover's
SR1_RC_CHAN parameter (ugv.parm). Until the first message the command is (0, 0).
"""

import math
from collections import deque

import numpy as np
import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import Point, TransformStamped
from mavros_msgs.msg import RCIn
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.exceptions import ParameterUninitializedException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from evader_estimation.input_diagnostics import (
    RateTracker,
    diagnostic_hardware_id,
    make_diagnostic,
    publish_diagnostics,
)
from evader_interfaces.msg import BeaconObservation, EkfDebug, RoverReprojection, TrackStatus
from evader_msg_io import Ros2TrackStatusPub
from evader_msg_io.urdf_config import (
    beacon_params_from_urdf,
    installed_urdf_text,
    rover_params_from_urdf,
)
from evader_py.estimation.beacon_detector import quat_to_matrix
from evader_py.estimation.rc_mapping import RcChannel, manual_command
from evader_py.estimation.rover_config import (
    ResolvedRover,
    encode_record,
    resolve_rover,
    resolved_config_record,
)
from evader_py.estimation.rover_ekf import EkfNoiseParams, RoverEkf
from evader_py.perception.model import BeaconParams, CameraModel, CameraParams
from evader_py.vehicles.rover import IPITCH, IROLL, ISTEER, IV, IX, IY, IYAW, IZ, NX, Rover

# TrackStatus message constant names for diagnostics.
STATUS_NAMES = {
    TrackStatus.ACQUIRING: "ACQUIRING",
    TrackStatus.LOCKED: "LOCKED",
    TrackStatus.COASTING: "COASTING",
    TrackStatus.LOST: "LOST",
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
        # Filter steps kept to rewind to a late frame's stamp; covers detector latency plus tf_wait_s.
        self.declare_parameter("history_s", 1.0)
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
        # 8-state RoverEkf noise parameters (defaults from evader_py.estimation.rover_ekf).
        default_noise = EkfNoiseParams()
        self.declare_parameter("ekf.q_std_per_sqrt_s", list(default_noise.q_std_per_sqrt_s))
        self.declare_parameter("ekf.r_pose_std", list(default_noise.r_pose_std))
        self.declare_parameter("ekf.p0_std", list(default_noise.p0_std))
        self.declare_parameter("ekf.nis_gate", float(default_noise.nis_gate or 0.0))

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
        self.lost_after_ns = int(float(p("lost_after_s")) * 1e9)
        self.locked_hold_ns = int(float(p("locked_hold_s")) * 1e9)
        self.process_dt_s = float(p("process_dt_s"))
        rover, urdf_text = self._resolve_rover(p("rover_model"))
        self.layout = self.beacon.points
        rover_params = rover_params_from_urdf(urdf_text)
        noise = EkfNoiseParams.from_dict(
            {
                "q_std_per_sqrt_s": p("ekf.q_std_per_sqrt_s"),
                "r_pose_std": p("ekf.r_pose_std"),
                "p0_std": p("ekf.p0_std"),
                "nis_gate": p("ekf.nis_gate"),
            }
        )
        self.ekf = RoverEkf(Rover(rover_params), noise, use_rk4=True)
        # Filter steps (t_ns, x, P, u): the state at t_ns and the command that drove it there.
        self.history: deque[tuple[int, np.ndarray, np.ndarray, np.ndarray]] = deque()
        self.history_ns = int(float(p("history_s")) * 1e9)
        self.last_fix_ns: int | None = None
        self.first_reject_ns: int | None = None  # first rejected fix since the last accepted one
        self.nis_count = 0
        self.nis_accepted_count = 0
        self.last_nis = math.nan
        # Latched once, so every bag records the rover, layout and beacon height this filter ran.
        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.config_pub = self.create_publisher(String, "~/resolved_config", latched)
        record = resolved_config_record(
            rover, node=self.get_fully_qualified_name(), process_dt_s=self.process_dt_s
        )
        self.config_pub.publish(String(data=encode_record(record)))
        self.tf = Buffer(cache_time=Duration(seconds=10.0))
        self.listener = TransformListener(self.tf, self, spin_thread=True)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, "/ugv/odom", 10)
        self.status = Ros2TrackStatusPub(self, "/ugv/track_status", frame_id=self.map)
        self.reprojection_pub = self.create_publisher(RoverReprojection, "~/reprojection", 10)
        self.ekf_debug_pub = self.create_publisher(EkfDebug, "~/ekf_debug", 10)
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
        self.frame_min_hz = 0.5 / self.process_dt_s
        self.status_hz = float(p("status_rate_hz"))
        self.create_timer(self.process_dt_s, self.on_predict_timer)
        self.create_timer(1.0 / self.status_hz, self.publish_status)
        self.create_timer(1.0, self.publish_diagnostics)
        self.rover_command = np.zeros(2, dtype=float)
        self.cam_model: CameraModel | None = None
        self.height = math.nan  # UAV height above the beacon plane at the last pose fix
        self.waiting: deque[BeaconObservation] = deque(maxlen=64)
        self.create_timer(1.0 / p("pair_rate_hz"), self.pair)

    def on_rc(self, msg: RCIn) -> None:
        """Store the manual steer and throttle command from the rover's RC input."""
        n = max(self.steer_ch, self.throttle_ch)
        if len(msg.channels) < n:
            return
        steer, throttle = manual_command(
            msg.channels[self.steer_ch - 1],
            msg.channels[self.throttle_ch - 1],
            self.steer_rc,
            self.throttle_rc,
            self.reverse_steer,
        )
        self.rover_command = np.array([steer, throttle], dtype=float)
        self.command_rate.tick(self.get_clock().now().nanoseconds)

    def on_info(self, msg: CameraInfo) -> None:
        """Record the bore camera intrinsics from the first camera info message."""
        if self.cam_model is not None:
            return
        k = msg.k
        self.cam_model = CameraModel(
            CameraParams(
                width_px=int(msg.width),
                height_px=int(msg.height),
                fx=float(k[0]),
                fy=float(k[4]),
                cx=float(k[2]),
                cy=float(k[5]),
            )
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

    def _track_state(self, now_ns: int) -> int:
        if self.ekf.x is None or self.last_fix_ns is None:
            return TrackStatus.ACQUIRING
        age = now_ns - self.last_fix_ns
        if age > self.lost_after_ns:
            return TrackStatus.LOST
        if age <= self.locked_hold_ns:
            return TrackStatus.LOCKED
        return TrackStatus.COASTING

    def on_predict_timer(self) -> None:
        """Predict the filter to now on the held RC command and publish odometry."""
        if self.ekf.x is None or not self.history:
            return
        now = self.get_clock().now()
        if now.nanoseconds > self.history[-1][0]:
            self._step_to(now.nanoseconds, self.rover_command)
        self.publish_odom(now.to_msg())
        self.publish_ekf_debug(now.to_msg(), EkfDebug.KIND_PREDICT)

    def _reset(self, stamp_ns: int, z_pose6: np.ndarray) -> None:
        """Restart the filter at ``stamp_ns`` from the fix, roll and pitch zeroed."""
        x0 = np.zeros(NX, dtype=float)
        x0[:6] = z_pose6
        x0[IROLL] = 0.0
        x0[IPITCH] = 0.0
        self.ekf.reset(x0)
        self.history.clear()
        self.history.append((stamp_ns, self.ekf.x, self.ekf.P, self.rover_command.copy()))
        self.last_fix_ns = stamp_ns
        self.first_reject_ns = None

    def _resolve_rover(self, rover_model: str) -> tuple[ResolvedRover, str | None]:
        """Resolve the rover and set the beacon LED layout and height. Returns (rover, URDF)."""
        urdf_text = installed_urdf_text(rover_model)
        led_override = optional_parameter(self, "led_layout_m")
        rover = resolve_rover(
            rover_model,
            description=urdf_text,
            led_layout_m=led_override,
            beacon_height_m=optional_parameter(self, "beacon_height_m"),
        )
        if urdf_text is not None:
            self.beacon, urdf_height = beacon_params_from_urdf(
                urdf_text,
                led_layout_override=list(led_override) if led_override is not None else None,
            )
            self.beacon_height = (
                float(optional_parameter(self, "beacon_height_m"))
                if optional_parameter(self, "beacon_height_m") is not None
                else urdf_height
            )
        else:
            self.beacon = BeaconParams(
                leds_beacon_m=tuple(tuple(float(v) for v in row) for row in rover.led_layout_body)
            )
            self.beacon_height = rover.beacon_height_m
        return rover, urdf_text

    def _step_to(self, t_ns: int, u: np.ndarray) -> None:
        """Predict the filter from the newest step to ``t_ns`` on ``u`` and record the step."""
        t0 = self.history[-1][0]
        if t_ns > t0:
            self.ekf.predict(u, (t_ns - t0) * 1e-9)
        self.history.append((t_ns, self.ekf.x, self.ekf.P, np.array(u, dtype=float)))
        while self.history[0][0] < t_ns - self.history_ns:
            self.history.popleft()

    def _rewind(self, stamp_ns: int) -> list[tuple[int, np.ndarray]] | None:
        """Move the filter to ``stamp_ns``; return the later steps to replay, oldest first.

        None, with the filter unchanged, when ``stamp_ns`` is older than the history.
        """
        if self.history[0][0] > stamp_ns:
            return None
        replay: list[tuple[int, np.ndarray]] = []
        while self.history[-1][0] > stamp_ns:
            t, _, _, u = self.history.pop()
            replay.append((t, u))
        replay.reverse()
        _, self.ekf.x, self.ekf.P, _ = self.history[-1]
        u = replay[0][1] if replay else self.rover_command
        self._step_to(stamp_ns, u)
        return replay

    def on_frame(
        self, obs: BeaconObservation, stamp: Time, cam: TransformStamped, uav: TransformStamped
    ) -> None:
        """Run one paired beacon frame through the 8-state EKF and publish outputs."""
        if self.cam_model is None:
            return

        r, t = cam.transform.rotation, cam.transform.translation
        R_mc = quat_to_matrix(r.x, r.y, r.z, r.w)
        t_mc = np.array([t.x, t.y, t.z], dtype=float)
        stamp_ns = stamp.nanoseconds

        nis_val = math.nan
        nis_ok = False
        innov = np.zeros(6, dtype=float)
        updated = False

        if obs.pose_valid:
            o = obs.pose.pose
            t_cr = np.array([o.position.x, o.position.y, o.position.z], dtype=float)
            R_cr = quat_to_matrix(
                o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w
            )
            t_map = R_mc @ t_cr
            self.height = float(-t_map[2])
            pos_w = t_mc + t_map
            R_wr = R_mc @ R_cr
            roll_w = float(math.atan2(R_wr[2, 1], R_wr[2, 2]))
            pitch_w = float(math.asin(max(-1.0, min(1.0, float(-R_wr[2, 0])))))
            yaw_w = float(math.atan2(R_wr[1, 0], R_wr[0, 0]))
            z_pose6 = np.array([pos_w[0], pos_w[1], pos_w[2], roll_w, pitch_w, yaw_w], dtype=float)

            reset = (
                self.ekf.x is None
                or self.last_fix_ns is None
                or (stamp_ns - self.last_fix_ns) > self.lost_after_ns
            )
            replay: list[tuple[int, np.ndarray]] = []
            if not reset:
                rewound = self._rewind(stamp_ns)
                if rewound is None:
                    return
                replay = rewound
                nis_val, nis_ok, innov = self.ekf.update_pose(z_pose6)
                t, _, _, u = self.history[-1]
                self.history[-1] = (t, self.ekf.x, self.ekf.P, u)
                self.nis_count += 1
                self.last_nis = nis_val
                if nis_ok:
                    self.nis_accepted_count += 1
                    self.last_fix_ns = stamp_ns
                    self.first_reject_ns = None
                    updated = True
                elif self.first_reject_ns is None:
                    self.first_reject_ns = stamp_ns
                self.publish_ekf_debug(
                    obs.header.stamp,
                    EkfDebug.KIND_POSE_6DOF,
                    innov=innov,
                    nis=nis_val,
                    accepted=nis_ok,
                )
                # Fixes rejected for locked_hold_s: the estimate, not the detector, has drifted.
                reset = (
                    self.first_reject_ns is not None
                    and stamp_ns - self.first_reject_ns >= self.locked_hold_ns
                )
            if reset:
                self._reset(stamp_ns, z_pose6)
                self.publish_ekf_debug(obs.header.stamp, EkfDebug.KIND_RESET, accepted=True)
                replay, updated, nis_ok, nis_val = [], True, True, math.nan
            self.publish_reprojection(obs.header, R_mc, t_mc, updated, nis_val, nis_ok)
            for t, u in replay:
                self._step_to(t, u)
            return

        if self.ekf.x is not None:
            self.publish_reprojection(obs.header, R_mc, t_mc, updated, nis_val, nis_ok)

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
        """Track diagnostic: combines stream health with actual TrackStatus and NIS stats."""
        rate = self.track_rate.rate_hz(now_ns)
        age = self.track_rate.age_s(now_ns)
        stream_level, stream_msg = _diag_level(
            rate, age, 0.5 * self.status_hz, 1.0, error_on_stall=True
        )
        state = self._track_state(now_ns)
        state_name = STATUS_NAMES[state]
        if state == TrackStatus.LOCKED:
            state_level = DiagnosticStatus.OK
        elif state in (TrackStatus.ACQUIRING, TrackStatus.COASTING):
            state_level = DiagnosticStatus.WARN
        else:
            state_level = DiagnosticStatus.ERROR
        if stream_level != DiagnosticStatus.OK:
            level = max(stream_level, state_level)
            message = f"{state_name}; {stream_msg}"
        else:
            level = state_level
            message = state_name
        acc_pct = (
            f"{100.0 * self.nis_accepted_count / self.nis_count:.1f}%"
            if self.nis_count > 0
            else "-"
        )
        x = self.ekf.x
        sd = np.sqrt(np.maximum(np.diag(self.ekf.P), 0.0)) if self.ekf.P is not None else None
        gate = self.ekf.noise.nis_gate
        return make_diagnostic(
            self.get_fully_qualified_name(),
            "track",
            diagnostic_hardware_id(self.get_namespace(), self.get_name()),
            level,
            message,
            rate_hz=_rate_text(rate),
            age_s=_age_text(age),
            topic="/ugv/track_status",
            state=state_name,
            nis=f"{self.last_nis:.2f}" if math.isfinite(self.last_nis) else "-",
            nis_gate=f"{gate:.2f}" if gate is not None else "off",
            nis_accepted=acc_pct,
            speed_mps=f"{x[IV]:.2f} ± {sd[IV]:.2f}" if x is not None and sd is not None else "-",
            steer_rad=f"{x[ISTEER]:.3f} ± {sd[ISTEER]:.3f}"
            if x is not None and sd is not None
            else "-",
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

    def publish_ekf_debug(
        self,
        stamp: TimeMsg,
        kind: int,
        *,
        innov: np.ndarray | None = None,
        nis: float = math.nan,
        accepted: bool = False,
        state: tuple[np.ndarray, np.ndarray] | None = None,
    ) -> None:
        """Publish 8-state EKF mean, marginal std, innovation, and NIS gate result.

        ``state`` is a coast prediction ``(x, P)``; the default is the filter's own state.
        """
        x, P = state if state is not None else (self.ekf.x, self.ekf.P)
        if x is None or P is None:
            return
        msg = EkfDebug()
        msg.header.stamp = stamp
        msg.header.frame_id = self.map
        msg.update_kind = int(kind)
        msg.state = [float(v) for v in x]
        msg.std = [float(v) for v in np.sqrt(np.maximum(np.diag(P), 0.0))]
        msg.innovation = [float(v) for v in (np.zeros(6) if innov is None else innov)]
        msg.nis = float(nis)
        msg.nis_gate = (
            float(self.ekf.noise.nis_gate) if self.ekf.noise.nis_gate is not None else math.nan
        )
        msg.accepted = bool(accepted)
        self.ekf_debug_pub.publish(msg)

    def publish_reprojection(
        self,
        header: Header,
        R_mc: np.ndarray,
        t_mc: np.ndarray,
        updated: bool,
        nis: float,
        nis_accepted: bool,
    ) -> None:
        """Publish the 3D estimate reprojected into this bore frame."""
        if self.ekf.x is None or self.cam_model is None:
            return
        x = self.ekf.x
        R_wr = Rotation.from_euler("xyz", x[IROLL : IYAW + 1]).as_matrix()
        pts_w = self.layout @ R_wr.T + x[IX : IZ + 1]
        uv, vis, pts_cam = self.cam_model.project(pts_w, R_mc, t_mc)
        msg = RoverReprojection(header=header, updated=updated)
        msg.x_m, msg.y_m, msg.z_m = float(x[IX]), float(x[IY]), float(x[IZ])
        msg.roll_rad, msg.pitch_rad, msg.yaw_rad = float(x[IROLL]), float(x[IPITCH]), float(x[IYAW])
        msg.nis = float(nis)
        msg.nis_accepted = bool(nis_accepted)
        vis_idx = [int(i) for i in range(len(vis)) if vis[i]]
        msg.led_ids = vis_idx
        msg.reprojected_px = [
            Point(x=float(uv[i, 0]), y=float(uv[i, 1]), z=float(pts_cam[i, 2])) for i in vis_idx
        ]
        msg.rms_residual_px = float("nan")
        self.reprojection_pub.publish(msg)

    def publish_odom(
        self, stamp: TimeMsg, x: np.ndarray | None = None, P: np.ndarray | None = None
    ) -> None:
        """Publish full 6DoF rover odometry and the map-to-rover transform.

        ``x``, ``P`` are a coast prediction; the default is the filter's own state.
        """
        if x is None or P is None:
            x, P = self.ekf.x, self.ekf.P
        if x is None or P is None:
            return
        q = Rotation.from_euler("xyz", x[IROLL : IYAW + 1]).as_quat()
        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = self.map
        od.child_frame_id = self.ugv
        od.pose.pose.position.x = float(x[IX])
        od.pose.pose.position.y = float(x[IY])
        od.pose.pose.position.z = float(x[IZ])
        od.pose.pose.orientation.x = float(q[0])
        od.pose.pose.orientation.y = float(q[1])
        od.pose.pose.orientation.z = float(q[2])
        od.pose.pose.orientation.w = float(q[3])
        od.pose.covariance = P[:6, :6].reshape(-1).tolist()
        od.twist.twist.linear.x = float(x[IV])
        tc = np.diag([-1.0] * 6)
        tc[0, 0] = float(P[IV, IV])
        od.twist.covariance = tc.reshape(-1).tolist()
        self.odom_pub.publish(od)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self.map
        tf_msg.child_frame_id = self.ugv
        tf_msg.transform.translation.x = float(x[IX])
        tf_msg.transform.translation.y = float(x[IY])
        tf_msg.transform.translation.z = float(x[IZ])
        tf_msg.transform.rotation = od.pose.pose.orientation
        self.tf_broadcaster.sendTransform(tf_msg)

    def publish_status(self) -> None:
        """Publish ACQUIRING / LOCKED / COASTING / LOST and the height above the beacon."""
        now = self.get_clock().now()
        self.track_rate.tick(now.nanoseconds)
        state = self._track_state(now.nanoseconds)
        age_msg = None
        if self.last_fix_ns is not None:
            age_msg = Duration(nanoseconds=now.nanoseconds - self.last_fix_ns).to_msg()
        self.status.publish(
            now.to_msg(),
            state=state,
            time_since_fix=age_msg,
            height_above_beacon_m=self.height,
            height_variance_m2=-1.0,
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
