# Car extended Kalman filter (car-ekf)

![Date Badge](https://img.shields.io/badge/Date-December_3,_2026-blue)
![Author Badge](https://img.shields.io/badge/Author-@MitchellDScott-blueviolet)
![AI Badge](https://img.shields.io/badge/AI-Generated-red)
![Design Status Badge](https://img.shields.io/badge/Design%20Status-Draft-orange)

> **Node status (2026-12-04).** `ugv_estimator` calls `predict` and a pixel update, and `predict` adds `PROCESS_NOISE_STD`. Sections that still say the node does not call the filter, predicts on a timer, calls `correct_pose`, publishes `/ugv/model_param`, or adds no process noise describe the earlier contract, not the node.

### 1. Introduction

- The filter fuses the car's manual command (its steering and throttle RC input) with a measurement, and publishes the car's position.
- The measurement is the pose-detector pose, or the LED pixels. Both functions live in `evader-py`. The notebooks under `evader-py/notebooks` exercise them.
- The same state carries the camera and IMU calibration: distortion and noise. A developer reads those values from `/ugv/model_param`.
- Four checks:
  1. Algebra check, no simulator. `evader-py/tests/test_ekf.py`.
  2. Analytical check. An ideal trajectory from `Model.step`, with measurements from the same package. No ROS node.
  3. SITL. The running estimator is `ugv_estimator`, started by `companion.launch.py` with `config:=sim`.
  4. Review. A developer opens the calibration from the host table or from `/ugv/model_param`.

### 2. Requirements & Constraints

- **FR-1 — Fused position estimate**: The filter accepts a measurement from the pose detector, or the pixel measurements, and the car's manual command, and updates the position estimate by fusing the supplied motion model with that measurement.
- **FR-2 — Retained calibration**: The filter may retain camera distortion, camera noise, and IMU calibration in the same state as the car's position.
- **FR-3 — Review record**: Retained parameters are written into the datasets and the logs so a developer can review them.
- **C-1 — Supplied models**: The motion model and the measurement model come from `evader-py`. This component is the recursion that calls them.

### 3. Technical Overview

- `evader-py` holds the process, the measurement, and the filter. It does not import ROS.
- The ROS node is `ugv_estimator`. Source `ros/src/evadersim_estimation/evadersim_estimation/ugv_estimator.py`. Executable `ugv_estimator` in package `evadersim_estimation`. `ros/src/evadersim_bringup/launch/companion.launch.py` starts it with node name `ugv_estimator` and namespace `ugv`. The sim companion service runs that launch with `config:=sim`.
- That file builds `example_parameters()` on the kinematic chassis, integrator `rk2`, sample time 0.05 s, and still publishes each beacon fix. It does not call `predict` yet. No second estimator is added.
- One predict and one update serve the host and the node.
- The node reads the beacon observation, the car's RC input, and the camera pose at the capture stamp. It reads no truth state, scenario identifier, or fault flag.
- Working precision is float64.

### 4. Proposed Architecture

#### 4.1 Models

The process is `evader_py.process.Model`. The measurement is `evader_py.measurement`.

```python
class Model:
    def step(self, state: State, command: Array, longitudinal_accel: float | None = None) -> State:
        """x_{k+1} = f(x_k, u_k)."""

    def jacobian_step(
        self, state: State, command: Array, longitudinal_accel: float | None = None
    ) -> Array: ...
```

- `command` is the car's manual command, `(steer, throttle)` in -1..1: the steering and throttle RC channels the car's flight controller reports on `/ugv/mavros/rc/in` (`mavros_msgs/RCIn`, from RC_CHANNELS), converted as ArduRover's Manual mode converts them (`evader_py.rc`: Rover's angle-type channel with trim and dead zone, and the steering flip while reversing). RC_CHANNELS carries an active RC override too. `steer_gain` and `throttle_gain` scale those two numbers into the lag targets. The same topic serves sim and field: a trainee, the scripted driver, a field driver, and the drone when it drives the car (a follow user, §8) all reach the car through its RC input.
- Not used: `/ugv/mavros/setpoint_raw/attitude`. ArduRover 4.5.7 applies an attitude target only in Guided, as a turn rate and a speed of thrust times the mode's default speed (Rover/GCS_Mavlink.cpp), and an armed car enters Guided only with a position estimate (Rover/mode.h, Rover/mode.cpp). This car has none (`ugv.parm`: no GPS, `EK3_SRC1_POSXY 0`). The car's servo output (`rc/out`) is downstream of Rover's slew and mixing, which the process model's delay and lag stand in for.
- When `longitudinal_accel` is omitted, the kinematic step computes it from the achieved throttle with the dynamic force law divided by mass. A passed value overrides. The dynamic chassis does not read it. Zero longitudinal speed is a normal kinematic step and a singular dynamic step.
- `example_parameters()` is the one coefficient set. Mass, yaw inertia, and the axle distances are the placeholder numbers in the sim model. Every other coefficient is a round number, status `example`. Nothing in the set is marked measured.

- `pixel_measurement` returns a `PixelUpdate` or `NoMeasurement`. `PixelUpdate.covariance` is the measurement-noise covariance. It does not include the filter covariance.
- `associate` pairs centroids inside a caller-supplied `gate_px`. The filter receives the paired centroids.
- `beacon_pose` and `pose_jacobian` are one detector pose, as translation then a Rodrigues vector. `correct_pose` updates from that vector. `pose_correction` accepts no candidate until a separation is supplied, so the filter does not call it.
- The camera pose at the capture stamp is an input. A frame that yields `NoMeasurement` leaves the filter on its prediction.

Between frames the filter repeats `Model.step` at the model's sample time. A measurement applies on the sample nearest its stamp [1], [2].

#### 4.2 Recursion

The recursion is `evader_py.ekf`.

```python
def predict(estimate, command, process, longitudinal_accel=None) -> Estimate: ...


def correct_pixels(estimate, centroids_px, draft, gate_px) -> Estimate: ...


def correct_pose(
    estimate, measured, camera_position_m, rotation_map_from_optical, cg_height_m
) -> Estimate: ...
```

- Predict replaces the motion block of the mean with `process.step` and propagates the covariance with `jacobian_step` [1]. Nothing is added. Calibration means are held.
- `correct_pixels` keeps the centroids that associate inside `gate_px` and drops the rest. It forms the innovation covariance as `H P Hᵀ + R` and applies the innovation [1]. `R` is the centroid variance on those coordinates.
- When `cam_sigma_px` is in the state, that value is the centroid std passed to `pixel_measurement`. When `dist_k1` through `dist_k3` are in the state, those five numbers replace the camera's distortion for the prediction.
- The pixel Jacobian is nonzero for `X`, `Y`, `phi`, and `cg_height` when that name is present. It has no column for the distortion coefficients, the centroid std, or the IMU calibration, so the update does not correct those states.
- `correct_pose` uses `pose_sensor_covariance()`, one 6×6 matrix, when the caller does not pass a covariance. A missing camera pose returns the estimate unchanged.
- The filter owns the estimate. The package owns the process function and the measurement function.

#### 4.3 Calibration state

`with_calibration` appends these names when they are absent. The initial values are the bring-up set. Distortion starts at zero, which is an unset calibration. Status of the noise scales and biases is `guess`. Status of `cam_sigma_px` is `assumed`.

| Name | Initial | Unit | Meaning |
|:-----|--------:|:-----|:--------|
| `dist_k1`, `dist_k2`, `dist_k3` | 0 | 1 | OpenCV radial coefficients |
| `dist_p1`, `dist_p2` | 0 | 1 | OpenCV tangential coefficients |
| `cam_sigma_px` | 0.3 | px | centroid std, from the measurement notebook |
| `gyro_bias_x`, `gyro_bias_y`, `gyro_bias_z` | 0 | rad/s | gyro bias |
| `accel_bias_x`, `accel_bias_y`, `accel_bias_z` | 0 | m/s² | accelerometer bias |
| `gyro_noise` | 0.01 | rad/s | gyro noise scale |
| `accel_noise` | 0.1 | m/s² | accelerometer noise scale |

The package has no IMU measurement, so the IMU names are held and published. A fixed parameter left out of the state is still written on the review record.

#### 4.4 What a developer opens

- The host prints `review_records`: every state name and its mean, then the fixed inputs with their status and source.
- The node publishes the pose and the velocity it has on `/ugv/odom` (`nav_msgs/Odometry`) and the same pose on TF `map` → `ugv/base_link`.
- Position `x` and `y` are `X` and `Y`. `z` is `cg_height` when that name is in the state, and otherwise the height the node already forms from the UAV pose. Yaw is `phi`. `twist.linear.x` is `v` or `vx`. `twist.linear.y` is `vy` when that name exists. `twist.angular.z` is `omega` when that name exists. Covariance entries for those components come from the estimate. Every other covariance diagonal entry stays `-1`, the node's mark for an unmeasured component.
- Calibration and the other names odometry cannot carry go on `/ugv/model_param` as `evadersim_interfaces/ModelParam`: `name`, `value`, `status`, and `source`, one sample of the whole vector. `run-datasets-design.md` already records `/ugv/odom`. The same bag records `/ugv/model_param`.

#### 4.5 ROS node

SITL and the field run the same node: `ugv_estimator`, from `companion.launch.py`. In the sim that launch is `config:=sim`. The contract is that the node imports `evader_py.ekf`, `evader_py.process`, and `evader_py.measurement`, and does not import simulation test code. It imports the process and builds the §4.1 sim model. It does not call the filter yet (§3). Topics below are absolute, so the launch namespace `ugv` does not prefix them.

- Subscribe to `/uav/beacon/observation` (`BeaconObservation`), as the node does now. Look up the camera pose in TF at the capture stamp, as the node does now.
- Subscribe to `/ugv/mavros/rc/in` and hold the latest converted `(steer, throttle)`. Before the first message the command is `(0, 0)`. Ask the car for RC_CHANNELS at `rc_rate_hz` through `/ugv/mavros/set_message_interval`: Rover's default rate for that stream is 1 Hz. The channel numbers and the car's RCn_MIN, TRIM, MAX and DZ are node parameters with no default; `config/sim.yaml` carries the sim car's, and the field values are unmeasured.
- On a timer at the model's sample time, call `predict` with that command. Publish `/ugv/odom`, the TF, and `/ugv/model_param`.
- When a beacon frame pairs with a camera pose, call `pixel_draft` and `correct_pixels`. A predicted LED with no centroid is omitted. `NoMeasurement` leaves the prediction. When the frame has no pixel update and `pose_valid` is set, call `correct_pose` on the detector pose converted to translation then a Rodrigues vector.
- `/ugv/track_status` stays the node's current acquiring, locked, and lost report. `lost_after_s` stays 0.5 s.

#### 4.6 When a step does not apply

- `NoMeasurement`: the prediction stands.
- `Model.step` raises, including the dynamic tire at zero longitudinal speed: the previous estimate stands, and the event is logged.

#### 4.7 Bring-up noise

These are the values the host check and the node use until a field or sim run replaces them. Status is `guess`, except the centroid std, which the measurement notebook already marks `assumed`. A predict adds no process noise.

The pose measurement noise is one 6×6 covariance, additive and white. It is diagonal. Translation 0.05 m. Rodrigues components 0.02 rad. The pixel measurement noise is `(0.3 px)²` on each associated centroid coordinate, independent.

### 5. Alternatives Considered

| Option | Tradeoff | Decision |
|:-------|:---------|:---------|
| Publish each beacon fix, as `ugv_estimator` does today | No state between frames, and no place to retain a calibration | Replaced by the predict and update above |
| Carry the calibration inside `Odometry` | The pose message has no named parameter fields | Pose stays on `/ugv/odom`. Calibration goes on `ModelParam` |

### 6. Verification & Validation

#### 6.1 Host, no simulator

`evader-py/tests/test_ekf.py` runs these steps.

1. Build the process with `example_parameters()`, on the measurement notebook's kinematic exercise: sample time 0.05 s, integrator `rk2`. The dynamic chassis is the singular-step check only.
2. Append the §4.3 calibration. Build the pixel measurement with `pixel_draft`, so the centroid std is the state's `cam_sigma_px`.
3. Script a command and propagate the process so the measurement comes from those same functions.
4. Run predict only. The mean follows `step`. The covariance is the propagated prior. The calibration means stay put.
5. Run the update on the generated pixels. A measurement equal to the prediction leaves the mean. A `NoMeasurement`, and a centroid outside the gate, leave the prediction.
6. An associated centroid offset moves the mean.
7. Confirm the review table contains `dist_k1`, `cam_sigma_px`, and `gyro_bias_z`, each with its value.

These checks use the example parameter set and the bring-up noise. They support no claim about this car. No numeric pass threshold is set.

#### 6.2 Analytical check, ideal model

This check uses the package only. It does not start `ugv_estimator` or Gazebo.

1. Build one `Model`. The exercise set is enough here: `example_parameters()`, kinematic chassis, `rk2`, sample time 0.05 s.
2. Script a command sequence and roll a trajectory with `Model.step`. That trajectory is the ideal state for this check.
3. At selected stamps, form pixels with `pixel_measurement` from that state, a scripted camera pose, and `bore_camera()`.
4. Start the filter from a different mean. `predict` uses the same commands. `correct_pixels` uses those pixels.
5. Record the estimate next to the ideal trajectory. The difference is the result. No meter bound is set.
6. Negative control: withhold the pixels, or feed pixels from another trajectory, and report the estimate against the same ideal trajectory.

The ideal trajectory is the model the filter is given. It does not validate `example_parameters()`.

The scripted camera pose isolates the filter, and this check closes no follow loop. Taking the camera pose from the quad plant (`../simulation/quad-plant-design.md`) with a user that holds a hover is the same check on a moving body. A follow user that reads the estimate is a later ideal-model check. Neither has a meter bound.

#### 6.3 SITL scenario

The estimator in the scenario is the `ugv_estimator` node from §4.5, the one `companion.launch.py` starts. The test runner records its `/ugv/odom` through `sim/evader_sim_py/ros_estimates.py`.

1. Launch `evadersim_bringup` `companion.launch.py` with `config:=sim`, which starts `ugv_estimator`.
2. Run one existing scenario. The node takes `/uav/beacon/observation`, the camera pose at the capture stamp, and `/ugv/mavros/rc/in`.
3. Confirm the bag contains `/ugv/odom` and `/ugv/model_param`, and that the parameter message carries the calibration names.
4. Leave the truth log outside the node. A comparison to truth is an offline read of that log.
5. One run is a demonstration. The seed set is unset. No meter bound is set.

The track and no-view procedures are scripted users. A follow scenario belongs to the follow user, not to this check.

The node builds the process and still publishes each beacon fix. This scenario does not run the filter until the node calls `predict`.

#### 6.4 Limits

- The checks do not establish the car dynamics, the measurement model, or the bring-up noise.
- They do not establish that the IMU calibration is observable. The package has no IMU measurement.
- A simulator run does not validate `example_parameters()`.

### 7. Performance & Resource Analysis

- The host run is offline. The node predicts at the model's sample time and updates on a frame.
- No resource bound is set.

### 8. Open Questions & Risks

- The planar separation. Until it is set, `pose_correction` accepts nothing. A detector pose that is already a single pose updates through `correct_pose`.
- The pixel Jacobian has no column for distortion or for the noise parameters, so those states are used and recorded and are not corrected.
- The package has no IMU measurement, so the IMU calibration is not corrected.
- The association `gate_px` the node passes to `correct_pixels`.
- A parked car with no RC input holds `(0, 0)`.
- When the drone drives the car, it is a user that supplies the same manual command the filter already reads, `(steer, throttle)` on `/ugv/mavros/rc/in`. The filter does not grow a setpoint input. How the companion's command reaches the car's RC input in the field is open: MAVLink RC override through mavros `rc/override` is the candidate, and whether ArduRover accepts an override from the companion's system id is unverified.
- The seed set and any numeric bound on a simulator comparison. None is set here.

### 9. Development Plan

| Phase | Delivers | Requirements | Effort | Status |
|:------|:---------|:-------------|:-------|:-------|
| 1. Filter in the model package | `evader_py.ekf`: `predict`, `correct_pixels`, `correct_pose` | FR-1, C-1 | — | Written |
| 2. Host check and the table | `evader-py/tests/test_ekf.py`, including the calibration rows and the bring-up noise | FR-2, FR-3 | — | Written |
| 3. Planar pose choice | `pose_correction` once a separation exists | FR-1 | — | Blocked |
| 4. Estimator node | `ugv_estimator.py`, launched by `companion.launch.py`, calls the package and publishes `/ugv/odom` and `/ugv/model_param` | FR-1, FR-3 | — | Planned |

### 10. Revision History

| Revision | Date | Author | Description |
|:---------|:-----|:-------|:------------|
| 1.0 | December 3, 2026 | Grok 4.7 | Pointed the SITL blockers at the wiring proposal. Affects C-1, FR-1, FR-2, FR-3. |
| 1.1 | December 3, 2026 | Claude | Command is the car's RC input on `/ugv/mavros/rc/in`, not the Guided attitude setpoint (Mr Scott, December 3). Affects FR-1. |
| 1.2 | December 3, 2026 | Claude | The drone driving the car is a user of the same manual command; §6.2 names the quad plant as a later camera-pose source (Mr Scott, December 3). Affects FR-1. |

## References

[1] G. Welch and G. Bishop, "An Introduction to the Kalman Filter," University of North Carolina at Chapel Hill, Tech. Rep. TR 95-041, Apr. 2004.

[2] F. L. Lewis, L. Xie, and D. Popa, *Optimal and Robust Estimation*, 2nd ed. Boca Raton, FL, USA: CRC Press, 2008, pp. 273–275, 283.
