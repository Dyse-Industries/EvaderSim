# Evader extended Kalman filter (evader-ekf)

![Date Badge](https://img.shields.io/badge/Date-December_3,_2026-blue)
![Author Badge](https://img.shields.io/badge/Author-@MitchellDScott-blueviolet)
![AI Badge](https://img.shields.io/badge/AI-Generated-red)
![Design Status Badge](https://img.shields.io/badge/Design%20Status-Draft-orange)

> **Node status (2026-12-05).** `ugv_estimator` warm-starts from a detector pose fix, then `predict`s on the held RC command (beacon frames and a `process_dt_s` timer) and updates from beacon centroids inside `gate_px`. Start is not a measurement update. `/ugv/track_status` reports LOCKED / COASTING / LOST. It does **not** publish `/ugv/model_param`. Sim `process_dt_s` is the bore IR period (≈1/30 s); host algebra checks still use 0.05 s.

### 1. Introduction

- The filter fuses the car's manual command (its steering and throttle RC input) with a measurement, and publishes the car's position.
- The measurement is the pose-detector pose, or the LED pixels. Both functions live in `evader-py`.
- The package may retain camera and IMU calibration in the same state. The node does not publish `/ugv/model_param` yet; host review uses `review_records` / the bag's `/ugv/odom` covariance.
- Three checks:
  1. Analytical check. An ideal trajectory from `Model.step`, with measurements from the same package. No ROS node (`python -m evader_py.host.scenario`).
  2. SITL. The running estimator is `ugv_estimator`, started by `companion.launch.py` with `config:=sim`.
  3. Review. A developer opens the calibration from the host table; `/ugv/model_param` when the node publishes it.

### 2. Requirements & Constraints

- **FR-1 — Fused position estimate**: The filter accepts a measurement from the pose detector, or the pixel measurements, and the car's manual command, and updates the position estimate by fusing the supplied motion model with that measurement.
- **FR-2 — Retained calibration**: The filter may retain camera distortion, camera noise, and IMU calibration in the same state as the car's position.
- **FR-3 — Review record**: Retained parameters are written into the datasets and the logs so a developer can review them.
- **C-1 — Supplied models**: The motion model and the measurement model come from `evader-py`. This component is the recursion that calls them.

### 3. Technical Overview

- `evader-py` holds the process, the measurement, and the filter. It does not import ROS.
- The ROS node is `ugv_estimator`. Source `ros/src/evader_estimation/evader_estimation/ugv_estimator.py`. Executable `ugv_estimator` in package `evader_estimation`. `ros/src/evader_companion/launch/companion.launch.py` starts it with node name `ugv_estimator` and namespace `ugv`. The sim companion service runs that launch with `config:=sim`.
- The node builds `example_parameters()` on the kinematic chassis, integrator `rk2`, and `process_dt_s` from parameters (sim: bore IR frame period ≈ 1/30 s). On each frame after start it steps `predict` up to the stamp, then a pixel update. A timer predicts at `process_dt_s` between frames. A detector pose fix starts (or restarts) the filter; that start frame is not also updated.
- One predict and one update API serve the host and the node.
- The node reads the beacon observation, the car's RC input, and the camera pose at the capture stamp. It reads no truth state, scenario identifier, or fault flag.
- Working precision is float64.

### 4. Proposed Architecture

#### 4.1 Models

The process is `evader_py.estimation.car_dynamics.Model`. The measurement is `evader_py.estimation.measurement`.

```python
class Model:
    def step(self, state: State, command: Array, longitudinal_accel: float | None = None) -> State:
        """x_{k+1} = f(x_k, u_k)."""

    def jacobian_step(
        self, state: State, command: Array, longitudinal_accel: float | None = None
    ) -> Array: ...
```

- `command` is the car's manual command, `(steer, throttle)` in -1..1: the steering and throttle RC channels the car's flight controller reports on `/ugv/mavros/rc/in` (`mavros_msgs/RCIn`, from RC_CHANNELS), converted as ArduRover's Manual mode converts them (`evader_py.estimation.rover_manual_rc`: Rover's angle-type channel with trim and dead zone, and the steering flip while reversing). RC_CHANNELS carries an active RC override too. `steer_gain` and `throttle_gain` scale those two numbers into the lag targets. The same topic serves sim and field: a trainee, the scripted driver, a field driver, and the drone when it drives the car (a follow user, §8) all reach the car through its RC input.
- Not used: `/ugv/mavros/setpoint_raw/attitude`. ArduRover 4.5.7 applies an attitude target only in Guided, as a turn rate and a speed of thrust times the mode's default speed (Rover/GCS_Mavlink.cpp), and an armed car enters Guided only with a position estimate (Rover/mode.h, Rover/mode.cpp). This car has none (`ugv.parm`: no GPS, `EK3_SRC1_POSXY 0`). The car's servo output (`rc/out`) is downstream of Rover's slew and mixing, which the process model's delay and lag stand in for.
- When `longitudinal_accel` is omitted, the kinematic step computes it from the achieved throttle with the dynamic force law divided by mass. A passed value overrides. The dynamic chassis does not read it. Zero longitudinal speed is a normal kinematic step and a singular dynamic step.
- `example_parameters()` is the one coefficient set. Mass, yaw inertia, and the axle distances are the placeholder numbers in the sim model. Every other coefficient is a round number, status `example`. Nothing in the set is marked measured.

- `pixel_measurement` returns a `PixelUpdate` or `NoMeasurement`. `PixelUpdate.covariance` is the measurement-noise covariance. It does not include the filter covariance.
- `associate` pairs centroids inside a caller-supplied `gate_px`. The filter receives the paired centroids.
- `beacon_pose` and `pose_jacobian` are one detector pose, as translation then a Rodrigues vector. `correct_pose` updates from that vector with an SO(3) residual and a default NIS gate (`POSE_NIS_GATE_95`, χ²₉₅ dof 6). The node calls it when `pose_valid`. `pose_correction` (candidate separation in the measurement package) remains unused.
- The camera pose at the capture stamp is an input. A frame that yields `NoMeasurement` leaves the filter on its prediction.

Between frames the filter repeats `Model.step` at the model's sample time. A measurement applies on the sample nearest its stamp [1], [2].

#### 4.2 Recursion

The recursion is `evader_py.estimation.ekf` (wrapped by `Estimator(arch, seeds)` per [`model-seeds-architecture-design.md`](model-seeds-architecture-design.md)).

```python
def predict(estimate, command, process, longitudinal_accel=None) -> Estimate: ...


def correct_pixels(estimate, centroids_px, draft, gate_px) -> Estimate: ...


def correct_pose(
    estimate,
    measured,
    camera_position_m,
    rotation_map_from_optical,
    cg_height_m,
    measurement_noise=None,
    nis_gate=POSE_NIS_GATE_95,
) -> Estimate | None: ...
```

- Predict replaces the motion block of the mean with `process.step` and propagates the covariance with `jacobian_step` [1]. Nothing is added. Calibration means are held.
- `correct_pixels` keeps the centroids that associate inside `gate_px` and drops the rest. It forms the innovation covariance as `H P Hᵀ + R` and applies the innovation [1]. `R` is the centroid variance on those coordinates.
- When `cam_sigma_px` is in the state, that value is the centroid std passed to `pixel_measurement`. When `dist_k1` through `dist_k3` are in the state, those five numbers replace the camera's distortion for the prediction.
- The pixel Jacobian is nonzero for `X`, `Y`, `phi`, and `cg_height` when that name is present. It has no column for the distortion coefficients, the centroid std, or the IMU calibration, so the update does not correct those states.
- `correct_pose` uses `pose_sensor_covariance()`, one 6×6 matrix, when the caller does not pass a covariance. Default `nis_gate` rejects poses whose NIS exceeds χ²₉₅ for six degrees of freedom; `None` disables the gate. A missing camera pose or a gated reject returns `None`.
- The filter owns the estimate. The package owns the process function and the measurement function.

#### 4.3 Calibration state (deferred)

> **Deferred:** Calibration states (`with_calibration`) and `/ugv/model_param` are not wired into the shipped node or the host verification harness (`model-verification-harness-design.md`). The filter currently holds these states with zero Jacobian columns and does not update them.

`with_calibration` appends these names when they are absent. The initial values are the bring-up set. Distortion starts at zero, which is an unset calibration. Status of the noise scales and biases is `guess`. Status of `cam_sigma_px` is `assumed`.

| Name | Initial | Unit | Meaning |
|:-----|--------:|:-----|:--------|
| `dist_k1`, `dist_k2`, `dist_k3` | 0 | 1 | OpenCV radial coefficients |
| `dist_p1`, `dist_p2` | 0 | 1 | OpenCV tangential coefficients |
| `cam_sigma_px` | 0.3 | px | centroid std, from the sizing note / bring-up |
| `gyro_bias_x`, `gyro_bias_y`, `gyro_bias_z` | 0 | rad/s | gyro bias |
| `accel_bias_x`, `accel_bias_y`, `accel_bias_z` | 0 | m/s² | accelerometer bias |
| `gyro_noise` | 0.01 | rad/s | gyro noise scale |
| `accel_noise` | 0.1 | m/s² | accelerometer noise scale |

The package has no IMU measurement, so the IMU names are held and published. A fixed parameter left out of the state is still written on the review record.

#### 4.4 What a developer opens

- The host prints `review_records`: every state name and its mean, then the fixed inputs with their status and source.
- The node publishes the pose and the velocity it has on `/ugv/odom` (`nav_msgs/Odometry`) and the same pose on TF `map` → `ugv/base_link`.
- Position `x` and `y` are `X` and `Y`. `z` is `cg_height` when that name is in the state, and otherwise the height the node already forms from the UAV pose. Yaw is `phi`. `twist.linear.x` is `v` or `vx`. `twist.linear.y` is `vy` when that name exists. `twist.angular.z` is `omega` when that name exists. Covariance entries for those components come from the estimate. Every other covariance diagonal entry stays `-1`, the node's mark for an unmeasured component.
- Calibration and the other names odometry cannot carry are intended for `/ugv/model_param` as `evader_interfaces/ModelParam`: `name`, `value`, `status`, and `source`, one sample of the whole vector. `run-datasets-design.md` already records `/ugv/odom`. The node does not publish `ModelParam` yet (§4.5).

#### 4.5 ROS node

SITL and the field run the same node: `ugv_estimator`, from `companion.launch.py`. In the sim that launch is `config:=sim`. The node imports `evader_py.estimation.ekf`, `evader_py.estimation.car_dynamics`, and `evader_py.estimation.measurement`, and does not import simulation test code. It builds the §4.1 kinematic model with `example_parameters()` and `process_dt_s`. Topics below are absolute, so the launch namespace `ugv` does not prefix them.

**Shipped behaviour**

- Subscribe to `/uav/beacon/observation` (`BeaconObservation`). Look up the camera pose in TF at the capture stamp (`tf_wait_s`, default 0.2 s).
- Subscribe to `/ugv/mavros/rc/in` and hold the latest converted `(steer, throttle)`. Before the first message the command is `(0, 0)`. Ask the car for RC_CHANNELS at `rc_rate_hz` (20 Hz in bring-up). The channel numbers and the car's RCn_MIN, TRIM, MAX and DZ are node parameters with no default; `config/sim.yaml` carries the sim car's, and the field values are unmeasured.
- On a beacon frame with a camera pose: if there is no estimate (or lock was lost), start from the detector pose in the map and publish; that start frame is not also updated. Otherwise call `predict` in steps of `process_dt_s` up to the frame stamp, then `pixel_draft` / `pixel_innovation` / `apply`. Prefer detector `led_ids` when present; otherwise pair inside `gate_px` (bring-up 12 px). Refresh `last_fix` when association succeeds. When `stabilize` is true, centroids are nadir-derotated and projection uses the matching camera attitude (`stabilizer-design.md`); the detector and FPV stay on raw images. A predicted LED with no centroid is omitted. `NoMeasurement` leaves the prediction.
- A timer predicts at `process_dt_s` between frames and publishes `/ugv/odom` so RC coasts the estimate when detections are sparse.
- Publish `/ugv/odom` and TF `map` → `ugv/base_link` after a start, after each later frame, and on the predict timer. `z` is `beacon_height_m` (0.13 m in sim).
- `/ugv/track_status` at `status_rate_hz` (10 Hz): ACQUIRING; LOCKED while an association is newer than `locked_hold_s`; COASTING while predicting without a fresh association; LOST after `lost_after_s` without an associated frame. Default `lost_after_s` 0.5 s; sim sets 5.0 s.

**Not shipped (package API / later node work)**

- `/ugv/model_param` (`ModelParam`) for calibration review on the bag.

#### 4.6 When a step does not apply

- `NoMeasurement`: the prediction stands.
- `Model.step` raises, including the dynamic tire at zero longitudinal speed: the previous estimate stands, and the event is logged.

#### 4.7 Bring-up noise

These are the values the host check and the node use until a field or sim run replaces them. Status is `guess`, except the centroid std, which the sizing note marks `assumed`.

The pose measurement noise is one 6×6 covariance, additive and white. It is diagonal. Translation 0.05 m. Rodrigues components 0.02 rad. The pixel measurement noise used on the ideal-model checks is `(0.3 px)²` on each associated centroid coordinate, independent. That value is **detector** bring-up \(\sigma_c\) only (`assumed`). Using detector-only \(R\) under SITL lean is a known model mismatch (bag `2026-12-04_19-27-34`).

`gate_px = 5` is valid only when inter-frame image motion is within about that gate. Uncompensated pursuit tilt makes that gate inconsistent with lean image motion.

`predict` adds `PROCESS_NOISE_STD` on the node and on the host replay; that addition is a bring-up guess, not part of the car dynamics model.

### 5. Alternatives Considered

| Option | Tradeoff | Decision |
|:-------|:---------|:---------|
| Publish each beacon fix without a filter | No state between frames, and no place to retain a calibration | Replaced by RC predict plus pixel update |
| Detector pose as the recurring measurement | Optical pose noise trips a NIS gate and starves the pixel path | Pose fix warm-starts only; centroids are the measurement |
| Carry the calibration inside `Odometry` | The pose message has no named parameter fields | Pose stays on `/ugv/odom`. Calibration goes on `ModelParam` |

### 6. Verification & Validation

#### 6.1 Sizing-note figures

`evader-py/tests/test_sizing.py` checks the rounded figures in `camera-localization-sizing.md` (focal length, layout metrics, range and bearing sigma). That note uses its own LED layout, not the car's.

#### 6.2 Analytical check, ideal model

This check uses the package only. It does not start `ugv_estimator` or Gazebo. Seed set: 20.

1. Build one `Model`. The exercise set is enough here: `example_parameters()`, kinematic chassis, `rk2`, sample time 0.05 s.
2. Script a command sequence and roll a trajectory with `Model.step`. That trajectory is the ideal state for this check.
3. At selected stamps, form pixels with `pixel_measurement` from that state, a scripted camera pose, and `bore_camera()`.
4. Start the filter from a different mean. `predict` uses the same commands. `correct_pixels` uses those pixels.
5. Record the estimate next to the ideal trajectory. The difference is the result.
6. Negative control: withhold the pixels, or feed pixels from another trajectory, and report the estimate against the same ideal trajectory.

The ideal trajectory is the model the filter is given. It does not validate `example_parameters()`.

The scripted camera pose isolates the filter, and this check closes no follow loop. Taking the camera pose from the quad plant (`../simulation/quad-plant-design.md`) with a user that holds a hover is the same check on a moving body (\(\sigma_{\mathrm{pose}}\approx 0\) relative to pursuit lean).

**Acceptance (ideal host).** NEES and NIS average per degree of freedom inside the 95% band on at least 90% of counted steps. Wrong-LED-pair seeds: 0 of 20. Matches `ekf-measurement-model-design.md` §6.2 ideal tier.

#### 6.2.1 Pursuit-tilt host check

Same filter and process as §6.2. Camera pose comes from the quad plant under follow or a scripted acceleration so plant lean enters the SITL envelope in `../simulation/quad-plant-design.md`. Centroids are raw (no image stabilize). `gate_px = 5`. \(R\) from detector \(\sigma_c\) only. Seed set: 20. Report association rate, wrong-pair rate, NEES, and NIS.

**Acceptance (pursuit-tilt raw).** Expected FAIL under the current filter: paired-frame fraction much below ideal, or NEES inside-band well below 50%, or position RMS well above 0.5 m. Negative control for the noise model. Reference: bag-matched host recreation (position RMS order 1–2 m, paired frames collapsed). No compensated PASS threshold is claimed here.

#### 6.3 SITL scenario

The estimator in the scenario is the `ugv_estimator` node from §4.5, the one `companion.launch.py` starts. The test runner records its `/ugv/odom` through `sim/evadersim-py/evadersim_py/ros_estimates.py`.

1. Launch `evader_companion` `companion.launch.py` with `config:=sim`, which starts `ugv_estimator`.
2. Run one existing scenario. The node takes `/uav/beacon/observation`, the camera pose at the capture stamp, and `/ugv/mavros/rc/in`.
3. Confirm the bag contains `/ugv/odom`. `/ugv/model_param` is not published yet (§4.5); calibration review on SITL waits on that topic.
4. Leave the truth log outside the node. A comparison to truth is an offline read of that log.
5. One run is a demonstration. Offline bag join reports numbers; it does not score a PASS on position under uncompensated lean.

**Reporting fields (unscored under lean):** tilt p95 and max; observation effective rate; fraction of inter-frame mean centroid jumps above `gate_px`; lock losses; position median and RMS; NEES and NIS fraction inside the band.

The track and no-view procedures are scripted users. A follow scenario belongs to the follow user, not to this check.

#### 6.4 Limits

- The checks do not establish the car dynamics or field noise. Ideal §6.2 accepts the detector bring-up only.
- They do not establish that the IMU calibration is observable. The package has no IMU measurement.
- A simulator run does not validate `example_parameters()`.
- Widening `gate_px` alone is not accepted as pursuit-tilt mitigation (`ekf-measurement-model-design.md` §6.2).

### 7. Performance & Resource Analysis

- The host run is offline. The node predicts at the model's sample time and updates on a frame.
- No resource bound is set.

### 8. Open Questions & Risks

- `pose_correction` (measurement-package candidate separation) is unused; a separation bound is unset.
- Rodrigues wrap near 180° looking down remains a risk for the pose residual under nadir viewing.
- The pixel Jacobian has no column for distortion or for the noise parameters, so those states are used and recorded and are not corrected.
- The package has no IMU measurement, so the IMU calibration is not corrected.
- Uncompensated pursuit tilt makes `gate_px = 5` inconsistent with lean image motion on the pixel path. Widening the gate alone is rejected (§6.4). Observation stabilize is a separate design (`stabilizer-design.md`); the live node enables it by default on the pixel path only.
- A parked car with no RC input holds `(0, 0)`.
- When the drone drives the car, it is a user that supplies the same manual command the filter already reads, `(steer, throttle)` on `/ugv/mavros/rc/in`. The filter does not grow a setpoint input. How the companion's command reaches the car's RC input in the field is open: MAVLink RC override through mavros `rc/override` is the candidate, and whether ArduRover accepts an override from the companion's system id is unverified.
- Host seed set is 20 (§6.2). Bags under lean report the §6.3 fields only.

### 9. Development Plan

| Phase | Delivers | Requirements | Effort | Status |
|:------|:---------|:-------------|:-------|:-------|
| 1. Filter in the model package | `evader_py.estimation.ekf`: `predict`, `correct_pixels`, `correct_pose` | FR-1, C-1 | — | Written |
| 2. Host ideal-model runner | `python -m evader_py.host.scenario` on the example set | FR-1 | — | Written |
| 3. Estimator node | `ugv_estimator.py` warm-starts from a pose fix, predicts on RC (frames + timer), pixel-updates, publishes `/ugv/odom` and LOCKED/COASTING/LOST | FR-1 | — | Written (sim/field) |
| 4. Review topic | Publish `/ugv/model_param`; optional timer predict | FR-3 | — | Planned |

### 10. Revision History

| Revision | Date | Author | Description |
|:---------|:-----|:-------|:------------|
| 1.0 | December 3, 2026 | Grok 4.7 | Pointed the SITL blockers at the wiring proposal. Affects C-1, FR-1, FR-2, FR-3. |
| 1.1 | December 3, 2026 | Claude | Command is the car's RC input on `/ugv/mavros/rc/in`, not the Guided attitude setpoint (Mr Scott, December 3). Affects FR-1. |
| 1.2 | December 3, 2026 | Claude | The drone driving the car is a user of the same manual command; §6.2 names the quad plant as a later camera-pose source (Mr Scott, December 3). Affects FR-1. |
| 1.3 | December 4, 2026 | Claude | Detector-only bring-up \(R\); pursuit-tilt host check and acceptance; SITL reporting fields; gate open item (Mr Scott, December 4). |
| 1.4 | December 4, 2026 | Claude | Renamed document from car-ekf to evader-ekf (Mr Scott, December 4). |
| 1.5 | December 4, 2026 | Claude | Aligned §3 / §4.5 with shipped node: frame predict + pixel update; no timer, `correct_pose`, or `model_param`; sim `lost_after_s` / `process_dt_s` (Mr Scott, December 4). |
| 1.6 | December 5, 2026 | Claude | Strip predictive-gate / compensated-PASS fork; keep tilt FAIL as open risk. |
| 1.7 | December 5, 2026 | Claude | Observation-level stabilize in the node before pixel update; FPV/detector raw. |
| 1.8 | December 5, 2026 | Claude | Shipped node: gated `correct_pose` XOR pixel update; start frame unchanged. |
| 1.9 | December 5, 2026 | Claude | Drop pose XOR; RC timer predict; pixel gate 12; LOCKED/COASTING/LOST (Mr Scott, December 5). |

## References

[1] G. Welch and G. Bishop, "An Introduction to the Kalman Filter," University of North Carolina at Chapel Hill, Tech. Rep. TR 95-041, Apr. 2004.

[2] F. L. Lewis, L. Xie, and D. Popa, *Optimal and Robust Estimation*, 2nd ed. Boca Raton, FL, USA: CRC Press, 2008, pp. 273–275, 283.
