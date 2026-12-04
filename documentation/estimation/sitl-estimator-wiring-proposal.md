# SITL wiring for the car estimator

> **Retired (2026-12-04).** Not a description of what runs. Done or superseded: the `evader-py` import, the process and the RC subscription are already in `ugv_estimator`. What the node does now is in [`../companion.md`](../companion.md); the remaining filter wiring is in [`car-ekf-design.md`](car-ekf-design.md).

**Status:** Draft proposal · **Date:** 2026-12-03

Related: `car-ekf-design.md` (the filter and the `ugv_estimator` contract), `car-dynamics-proposal.md` (the process), `companion_ros2_proposal.md` (one graph in sim and field).

`ugv_estimator` is the node `companion.launch.py` starts. It does not yet call `evader-py`. Three changes have to land before a SITL scenario runs the filter on the car the sim is driving.

## 1. The filter reads the car's RC input

Decided (Mr Scott, 2026-12-03): the estimator's command is the car's manual command, its steering and throttle RC channels as the car's flight controller reports them on `/ugv/mavros/rc/in`. The UGV mavros allowlist includes `rc_io`.

- `track_car` keeps driving the car by UDP to the SITL RC port, the same input path as the training page and a field transmitter (never RC override). The packet is steering, throttle, and a mode channel, computed in the scenario from Gazebo truth. The car reports those channels in RC_CHANNELS; nothing else is published.
- The scenario does not publish `/ugv/mavros/setpoint_raw/attitude`. ArduRover 4.5.7 applies an attitude target only in Guided, as a turn rate and a speed of thrust times the mode's default speed, and an armed car enters Guided only with a position estimate, which this car does not have (`ugv.parm`). A patch that took that path is kept outside the repo at `sim/results/cursor-setpoint-path-2026-12-03.patch`.
- RC_CHANNELS carries the sticks. It does not carry truth, a scenario name, or a fault flag. The scenario may still use truth to choose the sticks. That choice stays in the scenario.
- `find_car` drives nothing. The node holds `(0, 0)`, and the parked car is the case the process has to step through.
- `ugv_estimator` subscribes to the same topic in sim and field. It does not import the scenario. It asks the car for RC_CHANNELS at `rc_rate_hz` (Rover's default for that stream is 1 Hz), and converts the pulse widths with `evader_py.rc`.

## 2. The process takes a step from rest

In `evader-py`, and `ugv_estimator` builds it. `example_parameters()` is the one coefficient set: the sim model's mass, yaw inertia, and axle distances always replace the round numbers. An omitted `longitudinal_accel` on the kinematic chassis is the dynamic force law divided by mass, and a passed value still overrides. The node does not call `predict` yet.

- One constructor. Status `placeholder` on every coefficient taken from the sim model and `example` on every coefficient that is still a round number. The body-link mass in the SDF stays the placeholder it already is: the wheels are separate links, so that mass is not the single-track rigid mass. Nothing in the constructor is marked measured.
- When the caller omits `longitudinal_accel`, the kinematic step computes it from the achieved throttle with the same force law the dynamic model uses, divided by mass. A passed value still overrides. Zero speed is a normal kinematic step.
- `ugv_estimator` builds that constructor, kinematic chassis, integrator `rk2`, sample time 0.05 s. The sample time is the exercise rate already used by the notebooks. It is not a measured vehicle rate.

## 3. The companion image imports the package

The companion image build context is the repository root. The image runs `pip install --no-deps` on `evader-py`, so sim and field both import the package with no mount. `--no-deps` keeps the apt `python3-numpy` already in the image. The companion service bind-mounts only the `evader-py` project directory, at `/opt/evader-py`, plus its log folder. Its `environment` entry replaces the harness environment, so `PYTHONPATH=/sim` does not apply to it. The companion does not mount the sim tree, and it does not import the harness.

- When `pyproject.toml` is present at `/opt/evader-py`, the entrypoint runs `pip install -e --no-deps` so a source edit is what the node imports. The mount is the model tree, not `sim/`.
- `PYTHONPATH=/opt/evader-py` is that same path: the import package `evader_py` is the child of it. The repository root does not go on `PYTHONPATH`. From the repo root `evader_py` is not a package, so `evader_py.ekf` does not load.

## Left as they are

- `correct_pixels` still needs a `gate_px`. The algebra check uses 5. This proposal does not replace that number.
- `pose_correction` still accepts no planar pair. A single detector pose updates through `correct_pose`.
- The IMU names stay in the state and on `/ugv/model_param`. The package still has no IMU measurement.
- No meter bound is set for a SITL comparison. One scenario run is a demonstration. Truth stays in the harness log.

## Order

The image import can land first. The process change is what makes a parked car take a step. The RC input is what makes a driven scenario and the filter read one command.
