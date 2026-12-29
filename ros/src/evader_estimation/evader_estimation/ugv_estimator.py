#!/usr/bin/env python
"""Rover estimator: the evader-py rover filter, fed by beacon frames, the camera pose and the rover's RC input.

Each beacon frame is paired with the camera pose at its capture stamp (tf2 interpolates
between the mavros poses). Callbacks never block: frames wait in a short queue until the
UAV pose has passed their stamp, and are dropped if it hasn't within tf_wait_s of sim time.

For each paired frame with a valid detector pose, in stamp order:
1. Map the detector pose through the camera pose into a 6DoF fix [x, y, z, roll, pitch, yaw].
2. With no estimate, after lost_after_s without an accepted fix, or on the second rejected fix
   in a row, reset the RoverEkf (evader_py.estimation.rover_ekf) to the fix with roll and
   pitch zeroed. Speed and steering are kept.
3. Otherwise move the filter to the frame stamp and apply the pose update there. A fix whose
   NIS exceeds ekf.nis_gate is rejected and leaves the estimate unchanged.
4. Publish ~/ekf_debug and ~/reprojection at the frame stamp.

A timer predicts the filter every process_dt_s on the RC command held over that step and
publishes /ugv/odom, the TF map -> rover and ~/ekf_debug. The odometry and TF fade each
correction in over correction_fade_s; ~/ekf_debug is the filter itself. Each step is kept for history_s. A
frame older than the latest step rewinds to the last step before its stamp, is predicted to
its stamp on the command of the step that spans it, is updated, and the later steps are
re-predicted on their own commands. A frame older than the history is dropped.
/ugv/track_status reports ACQUIRING before the first fix, LOCKED within locked_hold_s of an
accepted fix with no fix rejected since, COASTING otherwise, and LOST after lost_after_s.

The rover and beacon models come from the description node's ``rover`` and ``beacon``
parameters. The node subscribes to its inputs and starts its timers once both have arrived.
A later value replaces the LED layout or the filter's rover.

Process and measurement noise are the ekf.* parameters (EkfNoiseParams), so the published
covariance is the filter's as configured, not a measured uncertainty. Height above the beacon
comes from the PnP range alone and goes on /ugv/track_status only.

The process command is the rover's manual command: its steering and throttle RC
channels as the rover's flight controller outputs them on /ugv/mavros/rc/out
(RC_CHANNELS, which carries an active RC override too), converted as ArduRover's
Manual mode converts them (evader_py.estimation.rc_mapping). The RC_CHANNELS rate is the rover's
SR1_RC_CHAN parameter (ugv.parm). Until the first message the command is (0, 0).
"""

import math
from collections import deque

import numpy as np
import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from diagnostic_msgs.msg import DiagnosticStatus
from evader_description.client import Ros2ModelParamClient
from geometry_msgs.msg import Point, PoseWithCovarianceStamped, TransformStamped
from mavros_msgs.msg import RCOut
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from evader_interfaces.msg import BeaconObservation, EkfDebug, RoverReprojection, TrackStatus
from evader_py.estimation.beacon_detector import quat_to_matrix
from evader_py.estimation.ground import GroundSurface, slope_from_normal
from evader_py.estimation.rc_mapping import RcChannel, manual_command
from evader_py.estimation.rover_ekf import CorrectionFade, EkfNoiseParams, RoverEkf
from evader_py.perception.model import BeaconParams, CameraModel, CameraParams
from evader_py.terrain import GroundSurfaceAdapter, TerrainSurface
from evader_py.vehicles.rover import (
    IPITCH,
    IROLL,
    ISTEER,
    IV,
    IX,
    IY,
    IYAW,
    IZ,
    NX,
    RigidBodyNLRover,
    RoverParams,
)
from evader_ros.diagnostics import DiagnosticsPublisher, RateTracker
from evader_ros.models import ModelRecord
from evader_ros.msg_io import Ros2TrackStatusPub

REJECTS_TO_RESET = 2  # rejected fixes in a row: the estimate, not the detector, is wrong

# TrackStatus message constant names for diagnostics.
STATUS_NAMES = {
    TrackStatus.ACQUIRING: "ACQUIRING",
    TrackStatus.LOCKED: "LOCKED",
    TrackStatus.COASTING: "COASTING",
    TrackStatus.LOST: "LOST",
}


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
        self.declare_parameter("vision_pose_topic", "/ugv/mavros/vision_pose/pose_cov")
        self.declare_parameter("publish_tf", False)
        self.declare_parameter(
            "tf_wait_s", 0.2
        )  # sim seconds an observation may wait for the UAV pose
        self.declare_parameter(
            "lost_after_s", 0.5
        )  # drop estimate after this without an association
        # Age since last association still reported as LOCKED; after that COASTING until lost.
        self.declare_parameter("locked_hold_s", 1.5)
        # Time constant that fades corrections into /ugv/odom and TF; 0 publishes the filter as is.
        self.declare_parameter("correction_fade_s", 0.0)
        self.declare_parameter("status_rate_hz", 10.0)
        self.declare_parameter("pair_rate_hz", 30.0)  # retry rate while frames wait for TF
        # Filter steps kept to rewind to a late frame's stamp; covers detector latency plus tf_wait_s.
        self.declare_parameter("history_s", 1.0)
        # The rover's RC input: channel numbers and RCn_MIN, RCn_TRIM, RCn_MAX, RCn_DZ as set on the
        # rover's flight controller. No default: the field values are unmeasured, so the field config
        # must set them. config/companion.yaml carries the sim rover's (ArduRover defaults).
        self.declare_parameter("steer_channel", Parameter.Type.INTEGER)
        self.declare_parameter("throttle_channel", Parameter.Type.INTEGER)
        self.declare_parameter("steer_rc", Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter("throttle_rc", Parameter.Type.INTEGER_ARRAY)
        # Filter. No default where the value is a property of the vehicle or the camera.
        # process_dt_s: the process step (the camera frame period in the sim).
        self.declare_parameter("process_dt_s", Parameter.Type.DOUBLE)
        # 8-state RoverEkf noise parameters (defaults from evader_py.estimation.rover_ekf).
        default_noise = EkfNoiseParams()
        self.declare_parameter("ekf.q_std_per_sqrt_s", list(default_noise.q_std_per_sqrt_s))
        self.declare_parameter("ekf.r_pose_std", list(default_noise.r_pose_std))
        self.declare_parameter("ekf.p0_std", list(default_noise.p0_std))
        self.declare_parameter("ekf.nis_gate", float(default_noise.nis_gate or 0.0))

    def __init__(self, *, tf_buffer: Buffer | None = None, **node_kwargs: object) -> None:
        """Declare the filter parameters and the beacon, camera, and RC interfaces."""
        super().__init__("ugv_estimator", **node_kwargs)
        self._shared_tf = tf_buffer
        self._declare_parameters()
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.steer_ch, self.throttle_ch = p("steer_channel"), p("throttle_channel")
        self.steer_rc, self.throttle_rc = RcChannel(*p("steer_rc")), RcChannel(*p("throttle_rc"))
        self.map, self.uav, self.ugv = p("map_frame"), p("uav_frame"), p("ugv_frame")
        self.tf_wait_ns = int(p("tf_wait_s") * 1e9)
        self.lost_after_ns = int(float(p("lost_after_s")) * 1e9)
        self.locked_hold_ns = int(float(p("locked_hold_s")) * 1e9)
        self.process_dt_s = float(p("process_dt_s"))
        self.noise = EkfNoiseParams.from_dict(
            {
                "q_std_per_sqrt_s": p("ekf.q_std_per_sqrt_s"),
                "r_pose_std": p("ekf.r_pose_std"),
                "p0_std": p("ekf.p0_std"),
                "nis_gate": p("ekf.nis_gate"),
            }
        )
        self.ekf: RoverEkf | None = None
        self.surface: TerrainSurface = GroundSurfaceAdapter(GroundSurface())
        self.layout: np.ndarray | None = None
        self._started = False
        # Filter steps (t_ns, x, P, u): the state at t_ns and the command that drove it there.
        self.history: deque[tuple[int, np.ndarray, np.ndarray, np.ndarray]] = deque()
        self.history_ns = int(float(p("history_s")) * 1e9)
        self.last_fix_ns: int | None = None
        self.rejects = 0  # fixes rejected since the last accepted one
        self.fade = CorrectionFade(float(p("correction_fade_s")))
        self.nis_count = 0
        self.nis_accepted_count = 0
        self.last_nis = math.nan
        self._camera_info_topic = p("camera_info_topic")
        self._vision_pose_topic = str(p("vision_pose_topic"))
        self._publish_tf = bool(p("publish_tf"))
        self._pair_period_s = 1.0 / p("pair_rate_hz")
        self.record = ModelRecord(self)
        self.record.record("ekf", self.noise)
        self.models = Ros2ModelParamClient(self)
        self.models.on_update("beacon", self.on_beacon)
        self.models.on_update("rover", self.on_rover)

    def on_beacon(self, text: str) -> None:
        """Use this LED layout from now on."""
        beacon = BeaconParams.from_json(text)
        self.layout = beacon.points
        self.record.record("beacon", beacon)
        self._start_when_ready()

    def on_rover(self, text: str) -> None:
        """Use this RigidBodyNLRover model (via its derived RoverROM) in the filter from now on."""
        params = RoverParams.from_json(text)
        rover = RigidBodyNLRover(params, surface=self.surface)
        self.record.record("rover", params)
        if self.ekf is None:
            self.ekf = RoverEkf(
                rover, self.noise, surface=self.surface, use_rk4=True, couple_terrain=False
            )
        else:
            self.ekf.rover = rover
        self._start_when_ready()

    def _start_when_ready(self) -> None:
        if self.ekf is not None and self.layout is not None and not self._started:
            self._started = True
            self._start()

    def _start(self) -> None:
        """Subscribe to the inputs and start the timers."""
        self.rover_command = np.zeros(2, dtype=float)
        self.cam_model: CameraModel | None = None
        self.height = math.nan  # UAV height above the beacon plane at the last pose fix
        self.waiting: deque[BeaconObservation] = deque(maxlen=64)
        if self._shared_tf is not None:
            self.tf = self._shared_tf
            self.listener = None
        else:
            self.tf = Buffer(cache_time=Duration(seconds=10.0))
            self.listener = TransformListener(self.tf, self, spin_thread=True)
        self.tf_broadcaster = TransformBroadcaster(self) if self._publish_tf else None
        self.odom_pub = self.create_publisher(Odometry, "~/odom", 10)
        self.vision_pose_pub = (
            self.create_publisher(PoseWithCovarianceStamped, self._vision_pose_topic, 10)
            if self._vision_pose_topic
            else None
        )
        self.status = Ros2TrackStatusPub(self, "/ugv/track_status", frame_id=self.map)
        self.reprojection_pub = self.create_publisher(RoverReprojection, "~/reprojection", 10)
        self.ekf_debug_pub = self.create_publisher(EkfDebug, "~/ekf_debug", 10)
        self.create_subscription(BeaconObservation, "/uav/beacon/observation", self.on_obs, 10)
        self.create_subscription(CameraInfo, self._camera_info_topic, self.on_info, 10)
        self.create_subscription(RCOut, "/ugv/mavros/rc/out", self.on_rc, 10)
        self.diagnostics = DiagnosticsPublisher(self)
        self.command_rate = RateTracker()
        self.obs_rate = RateTracker()
        self.track_rate = RateTracker()
        self.tf_rate = RateTracker()
        self._tf_miss = ""
        self._camera_frame = ""
        self.command_min_hz = 10.0  # half of SR1_RC_CHAN 20
        self.frame_min_hz = 0.5 / self.process_dt_s
        self.status_hz = float(self.get_parameter("status_rate_hz").value)
        self.create_timer(self.process_dt_s, self.on_predict_timer)
        self.create_timer(1.0 / self.status_hz, self.publish_status)
        self.create_timer(1.0, self.publish_diagnostics)
        self._pair_timer = self.create_timer(self._pair_period_s, self.pair)
        self._pair_timer.cancel()

    def on_rc(self, msg: RCOut) -> None:
        """Store the steer and throttle command from the rover's servo output.

        ``/ugv/mavros/rc/out`` reports post-mix physical servo PWM: ArduRover's
        ``AP_MotorsUGV`` has already flipped steering when reversing, so do not
        flip again here.
        """
        n = max(self.steer_ch, self.throttle_ch)
        if len(msg.channels) < n:
            return
        steer, throttle = manual_command(
            msg.channels[self.steer_ch - 1],
            msg.channels[self.throttle_ch - 1],
            self.steer_rc,
            self.throttle_rc,
            steering_reversed_when_reversing=False,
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
        """Hold the frame until its camera pose is in TF."""
        self._camera_frame = obs.header.frame_id
        self.obs_rate.tick(self.get_clock().now().nanoseconds)
        self.waiting.append(obs)
        self.pair()
        pair_timer = getattr(self, "_pair_timer", None)
        if self.waiting and pair_timer is not None and pair_timer.is_canceled():
            pair_timer.reset()

    def pair(self) -> None:
        """Look up waiting frames. Drop a frame that is still unpaired after tf_wait_s."""
        if not self.waiting:
            pair_timer = getattr(self, "_pair_timer", None)
            if pair_timer is not None and not pair_timer.is_canceled():
                pair_timer.cancel()
            return
        now_ns = self.get_clock().now().nanoseconds
        while self.waiting:
            obs = self.waiting[0]
            stamp = Time.from_msg(obs.header.stamp)
            try:
                cam = self.tf.lookup_transform(self.map, obs.header.frame_id, stamp)
            except TransformException as e:
                if now_ns - stamp.nanoseconds <= self.tf_wait_ns:
                    return
                self._tf_miss = str(e)
                self.waiting.popleft()
                continue
            self._tf_miss = ""
            self.tf_rate.tick(now_ns)
            self.waiting.popleft()
            self.on_frame(obs, stamp, cam)
        pair_timer = getattr(self, "_pair_timer", None)
        if pair_timer is not None and not pair_timer.is_canceled():
            pair_timer.cancel()

    def _track_state(self, now_ns: int) -> int:
        if self.ekf.x is None or self.last_fix_ns is None:
            return TrackStatus.ACQUIRING
        age = now_ns - self.last_fix_ns
        if age > self.lost_after_ns:
            return TrackStatus.LOST
        if age <= self.locked_hold_ns and self.rejects == 0:
            return TrackStatus.LOCKED
        return TrackStatus.COASTING

    def on_predict_timer(self) -> None:
        """Predict the filter to now on the held RC command and publish odometry."""
        if self.ekf.x is None or not self.history:
            return
        now = self.get_clock().now()
        if now.nanoseconds > self.history[-1][0]:
            self._step_to(now.nanoseconds, self.rover_command)
        self.publish_odom(
            now.to_msg(), *self.fade.output(self.ekf.x, self.ekf.P, now.nanoseconds * 1e-9)
        )
        self.publish_ekf_debug(now.to_msg(), EkfDebug.KIND_PREDICT)

    def _reset(self, stamp_ns: int, z_pose6: np.ndarray) -> None:
        """Restart the filter at ``stamp_ns`` from the fix, keeping speed and steering."""
        x0 = np.zeros(NX, dtype=float) if self.ekf.x is None else self.ekf.x.copy()
        x0[:6] = z_pose6
        surface = getattr(self, "surface", None)
        sq = (
            surface.query(np.array([float(z_pose6[0]), float(z_pose6[1])], dtype=float))
            if surface is not None
            else None
        )
        if sq is not None and float(sq.confidence) > 0.1:
            gx, gy = float(sq.grad[0]), float(sq.grad[1])
            cy, sy = math.cos(float(z_pose6[5])), math.sin(float(z_pose6[5]))
            x0[IROLL] = math.atan(-gx * sy + gy * cy)
            x0[IPITCH] = math.atan(gx * cy + gy * sy)
        else:
            x0[IROLL] = 0.0
            x0[IPITCH] = 0.0
        self.ekf.reset(x0)
        self.history.clear()
        self.history.append((stamp_ns, self.ekf.x, self.ekf.P, self.rover_command.copy()))
        self.last_fix_ns = stamp_ns
        self.rejects = 0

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

    def _beacon_pose_in_map(
        self, obs: BeaconObservation, R_mc: np.ndarray, t_mc: np.ndarray
    ) -> tuple[np.ndarray, float]:
        """Map one detector pose from the camera frame into ``[x, y, z, roll, pitch, yaw]``."""
        o = obs.pose.pose
        t_cr = np.array([o.position.x, o.position.y, o.position.z], dtype=float)
        R_cr = quat_to_matrix(o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w)
        t_map = R_mc @ t_cr
        pos_w = t_mc + t_map
        R_wr = R_mc @ R_cr
        roll_w = float(math.atan2(R_wr[2, 1], R_wr[2, 2]))
        pitch_w = float(math.asin(max(-1.0, min(1.0, float(-R_wr[2, 0])))))
        yaw_w = float(math.atan2(R_wr[1, 0], R_wr[0, 0]))
        return np.array([pos_w[0], pos_w[1], pos_w[2], roll_w, pitch_w, yaw_w], dtype=float), float(
            -t_map[2]
        )

    def on_frame(self, obs: BeaconObservation, stamp: Time, cam: TransformStamped) -> None:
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
            z_pose6, self.height = self._beacon_pose_in_map(obs, R_mc, t_mc)

            head = self.ekf.x
            lost = head is not None and stamp_ns - self.last_fix_ns > self.lost_after_ns
            replay: list[tuple[int, np.ndarray]] = []
            if head is not None:
                rewound = self._rewind(stamp_ns)
                if rewound is None:
                    return
                replay = rewound
                if not replay:
                    head = self.ekf.x
            reset = head is None or lost
            if not reset:
                nis_val, nis_ok, innov = self.ekf.update_pose(z_pose6)
                t, _, _, u = self.history[-1]
                self.history[-1] = (t, self.ekf.x, self.ekf.P, u)
                self.nis_count += 1
                self.last_nis = nis_val
                if nis_ok:
                    self.nis_accepted_count += 1
                    self.last_fix_ns = stamp_ns
                    self.rejects = 0
                    updated = True
                else:
                    self.rejects += 1
                self.publish_ekf_debug(
                    obs.header.stamp,
                    EkfDebug.KIND_POSE_6DOF,
                    innov=innov,
                    nis=nis_val,
                    accepted=nis_ok,
                )
                reset = self.rejects >= REJECTS_TO_RESET
            if reset:
                self._reset(stamp_ns, z_pose6)
                self.publish_ekf_debug(obs.header.stamp, EkfDebug.KIND_RESET, accepted=True)
                updated, nis_ok, nis_val = True, True, math.nan
            if updated:
                self._update_ground_surface(z_pose6)
                self.publish_vision_pose(obs.header.stamp, z_pose6, self.ekf.noise.R_pose)
            self.publish_reprojection(obs.header, R_mc, t_mc, updated, nis_val, nis_ok)
            for t, u in replay:
                self._step_to(t, u)
            if head is None or lost:
                self.fade.clear()
            else:
                self.fade.add(head, self.ekf.x)
            return

        if self.ekf.x is not None:
            self.publish_reprojection(obs.header, R_mc, t_mc, updated, nis_val, nis_ok)

    def _update_ground_surface(self, z_pose6: np.ndarray) -> None:
        """Feed accepted beacon height & normal samples into the live GroundSurfaceAdapter."""
        surf = getattr(self, "surface", None)
        if not isinstance(surf, GroundSurfaceAdapter):
            return
        bh = self.ekf.rover.params.beacon_height_m
        r_std = self.ekf.noise.r_pose_std
        surf.ground.add(
            float(z_pose6[0]),
            float(z_pose6[1]),
            float(z_pose6[2]) - bh,
            sigma=max(float(r_std[2]), 0.05),
        )
        R_wr = Rotation.from_euler("xyz", z_pose6[3:6]).as_matrix()
        slope = slope_from_normal(R_wr[:, 2])
        if slope is not None:
            surf.ground.add_slope(
                float(z_pose6[0]),
                float(z_pose6[1]),
                slope[0],
                slope[1],
                sigma=max(0.5 * (float(r_std[3]) + float(r_std[4])), 0.05),
            )

    def publish_diagnostics(self) -> None:
        """Publish command, observation, TF, and track-status rates as one array."""
        now_ns = self.get_clock().now().nanoseconds
        self.diagnostics.publish(
            [
                self._stream_status(
                    now_ns,
                    "command",
                    self.command_rate,
                    min_hz=self.command_min_hz,
                    stall_s=1.0,
                    error_on_stall=True,
                    topic="/ugv/mavros/rc/out",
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
        return self.diagnostics.status(
            "track",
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
        return self.diagnostics.status(
            name,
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
    ) -> None:
        """Publish 8-state EKF mean, marginal std, innovation, and NIS gate result."""
        if self.ekf_debug_pub.get_subscription_count() == 0:
            return
        x, P = self.ekf.x, self.ekf.P
        if x is None or P is None:
            return
        msg = EkfDebug()
        msg.header.stamp = stamp
        msg.header.frame_id = self.map
        msg.update_kind = int(kind)
        msg.state = [float(v) for v in x[:8]]
        msg.std = [float(v) for v in np.sqrt(np.maximum(np.diag(P)[:8], 0.0))]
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
        if self.reprojection_pub.get_subscription_count() == 0:
            return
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

    def publish_vision_pose(self, stamp: TimeMsg, z_pose6: np.ndarray, R_pose: np.ndarray) -> None:
        """Publish one gated, un-faded world-frame vision fix to ArduRover EKF3."""
        pub = getattr(self, "vision_pose_pub", None)
        if pub is None:
            return
        qx, qy, qz, qw = Rotation.from_euler("xyz", z_pose6[3:6]).as_quat().tolist()
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.map
        msg.pose.pose.position.x = float(z_pose6[0])
        msg.pose.pose.position.y = float(z_pose6[1])
        msg.pose.pose.position.z = float(z_pose6[2])
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.pose.covariance = np.asarray(R_pose, dtype=float).reshape(-1).tolist()
        pub.publish(msg)

    def publish_odom(self, stamp: TimeMsg, x: np.ndarray, P: np.ndarray) -> None:
        """Publish full 6DoF rover odometry on ``~/odom`` and optionally the map-to-rover TF."""
        qx, qy, qz, qw = Rotation.from_euler("xyz", x[[IROLL, IPITCH, IYAW]]).as_quat().tolist()
        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = self.map
        od.child_frame_id = self.ugv
        od.pose.pose.position.x = float(x[IX])
        od.pose.pose.position.y = float(x[IY])
        od.pose.pose.position.z = float(x[IZ])
        od.pose.pose.orientation.x = qx
        od.pose.pose.orientation.y = qy
        od.pose.pose.orientation.z = qz
        od.pose.pose.orientation.w = qw
        od.pose.covariance = P[:6, :6].reshape(-1).tolist()
        od.twist.twist.linear.x = float(x[IV])
        tc = np.diag([-1.0] * 6)
        tc[0, 0] = float(P[IV, IV])
        od.twist.covariance = tc.reshape(-1).tolist()
        self.odom_pub.publish(od)

        if self.tf_broadcaster is not None:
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
