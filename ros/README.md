# Companion ROS 2 workspace

ROS 2 Jazzy workspace for the UAV companion computer. One image, `evader-companion`, runs in the simulation and on the Raspberry Pi 5; the two differ only by the config file passed at launch (`config:=sim` or `config:=field`). Node by node: [`ARCHITECTURE.md`](ARCHITECTURE.md).

## Layout

Each package under `src/` has its own short guide:

| Path | Contents |
| :--- | :--- |
| `src/evader_interfaces/` | Messages `BeaconObservation`, `TrackStatus`, `FlightPhase`, `ModelParam`, `RoverReprojection`, `RoverDriveCommand`; actions `HoverAt`, `FollowCar`, `DriveTrajectory`. `ModelParam` is published on `/companion/run_stats` |
| `src/evader_companion/` | `launch/companion.launch.py`, `launch/rqt.launch.py`, `launch/play.launch.py`, `perspectives/evadersim.perspective`, `config/{sim,field}.yaml`, `config/mavros/`, `config/mavlink-router/`, `config/mounts/sim.yaml` (field mounts unmeasured) |
| `src/evader_description/` | Rover and quad URDFs. See [`src/evader_description/README.md`](src/evader_description/README.md) |
| `src/evader_perception/` | `beacon_detector` and `bore_debug_view`. The solver is `evader_py.estimation.beacon_detector` |
| `src/evader_estimation/` | `ugv_estimator`: the car filter on `/ugv/odom`, and `/ugv/track_status` |
| `src/evader_guidance/` | `uav_goal_server` and `ugv_goal_server`: one goal at a time per vehicle. `uav_setpoint_controller`: sole setpoint publisher |
| `src/evader_operator/` | Operator console, control latches, and the car RC mux. See [`src/evader_operator/README.md`](src/evader_operator/README.md) |
| `docker/Dockerfile` | `companion` target: ROS 2 Jazzy base, mavros, mavlink-router (pinned), the built workspace in `/opt/evader`, and `evader-py` in `/opt/.venv` with its pinned NumPy and OpenCV |
| `compose.yaml` | `companion` and `dev`; see [`../documentation/compose.md`](../documentation/compose.md) |

## Build

Run from this `ros/` directory. The image context is the repository root, so the build can install `../evader-py`.

This tags the same `evader-companion:dev` that the sim uses, but as root. Before running the sim, rebuild it from `sim/` ([why](../documentation/compose.md)).

```bash
docker compose build companion
docker compose run --rm companion ros2 interface list | grep evader_
docker compose run --rm companion ros2 launch evader_companion companion.launch.py config:=sim
```

On an Apple Silicon Mac, `docker compose build` produces linux/arm64, the Pi 5 architecture. Both architectures in one tag:

```bash
docker buildx build --platform linux/amd64,linux/arm64 -f docker/Dockerfile --target companion -t evader-companion:dev ..
```

## Development loop

```bash
docker compose run --rm dev colcon build --merge-install
docker compose run --rm dev bash    # sources /ws/install on top of the image
```

## Editor

Autocomplete for `rclpy` and the message packages uses a dev container built on this image. It is not a compose service. [`../CONTRIBUTING.md`](../CONTRIBUTING.md).
