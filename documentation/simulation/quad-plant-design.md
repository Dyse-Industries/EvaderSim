# Quad plant (quad-plant)

**Status:** Draft · **Date:** 2026-12-03 · Revised 2026-12-04 (SITL lean envelope) · Coefficients are `example` unless marked `measured`.

Related: `../estimation/estimator-analysis-tools-proposal.md` (the runner that steps it), `../perception/camera-localization-sizing.md` §7 (the lean relation), `../datasets/run-datasets-design.md` §4.7 (the quad system-identification set that would fit it), `evader_py/follow.py` (a user of it).

## 1. Purpose

The quad from a command to a pose, for host checks. It replaces the analysis runner's camera path that chased the truth car. Nothing else in `documentation/` specifies this.

## 2. Input

The command the companion already sends: `/uav/mavros/setpoint_velocity/cmd_vel` (`geometry_msgs/TwistStamped`), an ENU velocity and an ENU yaw rate. Today the `FollowCar` goal in `uav_goal_server` publishes it through `evader_py.guidance.follow.follow_command`. A yaw rate, not a yaw angle, because that is what the topic carries.

## 3. Step

Sample time `dt`, one time constant `tau` (status `example`):

- Velocity: first-order tracking of the commanded ENU velocity, all three axes. `a = (v_cmd - v) / tau`, `v += a dt`.
- Position: integrated from the achieved velocity.
- Yaw: the yaw rate tracks the commanded rate with the same `tau`; yaw is its integral.

ArduCopter's position, velocity and attitude loops appear only as this lag.

## 4. Attitude and camera

- Thrust direction is `a + a_drag + g ẑ`, with `a` from the step and `a_drag = c_d |v_h| v_h` along the horizontal velocity, the sizing note's lean relation (§7) in vector form. `c_d` is `example`, default 0.
- Tilt is capped at `max_tilt` (`example`, 30°). ArduCopter caps lean with `ANGLE_MAX`; the field value is not read here.
- **Commanded lean** \(\theta \approx \arctan(|a|/g)\) (capped) is the dominant camera-pose disturbance for the car estimator. White navigation attitude noise on the wire is additive and is not a substitute for that lean.
- Body z is the thrust direction; body x is the yaw heading projected onto the plane normal to it.
- The bore camera is `bore_camera()`'s mount on that body pose (`camera_in_map`). No second attitude model.

## 5. Two poses

- **Plant pose:** position, velocity, yaw, attitude. A label. Written to the harness file, never read by a user or the filter.
- **Reported pose:** the plant pose plus navigation error applied on the wire: a constant attitude bias per run, white attitude noise and white position noise per frame. All three are `example`, default 0 until measured. The filter and the users read only this pose. Do not encode a fixed white attitude std (for example 0.7°) as “the” tilt model; lean comes from §4.
- A reported pose can also be missing at a capture stamp, the measurement model's dropout case. Not built in `evader_py.host.plant.quad`.
- No pose covariance is published yet. Until one is, \(\sigma_{\mathrm{pose}}\) in `ekf-measurement-model-design.md` §4.2 still budgets image motion from the lean envelope below.

### 5.1 Provisional SITL lean envelope

Status: `measured` on this Gazebo / ArduCopter stack from session `2026-12-04_19-27-34`; not field-validated. Host scenarios that claim a noisy camera for estimator stress must drive plant lean into this band, or document a smaller design tilt \(\theta_d\).

| Quantity | Value |
| :--- | ---: |
| Tilt from vertical p50 / p95 / max | ≈ 0.7° / 8.5° / 17.3° |
| \|roll\| p95 | ≈ 4.7° |
| \|pitch\| p95 | ≈ 7.0° |

At about 18 m and \(f_x \approx 1109\), 5° of tilt is about 97 px of image shift; p95 tilt is about 173 px.

## 6. Left out

The follow law, the car and the estimator. Timestamp error, vibration, wind. Ground effect and takeoff.

## 7. Verification

- A fit to the quad rows of the system-identification dataset (`run-datasets-design.md` §4.7) would replace `tau` and `c_d`. Until then they stay `example`. The plant is exercised by `python -m evader_py.host.scenario`; that run is not a pass line.

## 8. Open

- `tau` and `c_d` for the sim quad and the field quad. Unmeasured.
- The navigation error magnitudes. Unmeasured; defaults stay 0.
- Whether the quad publishes a pose covariance the filter can use.
- Field tilt envelope. The §5.1 numbers are SITL-only.
