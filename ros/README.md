# Companion ROS 2 workspace

ROS 2 Jazzy workspace for the UAV companion computer. One image, `evader:ros`, runs in the simulation and on the Raspberry Pi 5. Both load `config/companion.yaml`. `config:=sim` or `config:=field` selects the mavlink router, the Gazebo bridge, the operator transport, and the clock. Node by node: [`ARCHITECTURE.md`](ARCHITECTURE.md).

## Layout

Each package under `src/` has its own short guide:

| Path | Contents |
| :--- | :--- |
| `src/evader_interfaces/` | Messages `BeaconObservation`, `TrackStatus`, `FlightPhase`, `ModelParam`, `RoverReprojection`, `RoverDriveCommand`; actions `HoverAt`, `FollowRover`, `DriveTrajectory`. `ModelParam` is published on `/companion/run_stats` |
| `src/evader_ros/` | Shared ROS edge: QoS, MAVROS clients, diagnostics, lifecycle management, message builders. See [`src/evader_ros/README.md`](src/evader_ros/README.md) |
| `src/evader_companion/` | `launch/companion.launch.py`, `launch/rqt.launch.py`, `launch/play.launch.py`, `perspectives/evadersim.perspective`, `config/companion.yaml`, `config/mavros/`, `config/mavlink-router/`, `config/gz_bridge/`, `config/mounts/sim.yaml` (field mounts unmeasured) |
| `src/evader_description/` | Rover and quad URDFs. See [`src/evader_description/README.md`](src/evader_description/README.md) |
| `src/evader_perception/` | `beacon_detector` and `bore_debug_view`. The solver is `evader_py.estimation.beacon_detector` |
| `src/evader_estimation/` | `ugv_estimator`: the rover filter on `/ugv/odom`, and `/ugv/track_status` |
| `src/evader_guidance/` | `uav_goal_server` and `ugv_goal_server`: one goal at a time per vehicle; they publish the setpoints |
| `src/evader_operator/` | Operator console, control latches, and the rover RC mux. See [`src/evader_operator/README.md`](src/evader_operator/README.md) |
| `docker/Dockerfile` | `companion` target, tagged `evader:ros`: ROS 2 Jazzy base, mavros, mavlink-router (pinned), ros_gz_bridge, the built workspace in `/opt/evader`, and `evader-py` plus `evadersim-py` installed editable from `/src` into the system Python |
| `compose.yaml` | `companion` for the field; see [`../documentation/compose.md`](../documentation/compose.md) |

## Build

Run from this `ros/` directory. The image context is the repository root. The tag is `evader:ros`. Built from here, the image user is root. `evadersim build companion` from `sim/` rebuilds the same tag as the host user ([why](../documentation/compose.md)).

```bash
docker compose build companion
docker compose run --rm companion ros2 interface list | grep evader_
docker compose run --rm companion ros2 launch evader_companion companion.launch.py config:=field
```

On an Apple Silicon Mac, `docker compose build` produces linux/arm64, the Pi 5 architecture. Both architectures in one tag:

```bash
docker buildx build --platform linux/amd64,linux/arm64 -f docker/Dockerfile --target companion -t evader:ros ..
```

## Development loop

The sim mounts `src/` at `/ws/src` over the `--symlink-install` workspace, so a node edit is what the next start of that process runs. A new file, a new entry point, or a message change needs `evadersim build companion`.

## Editor

Autocomplete for `rclpy` and the message packages uses a dev container built on this image. It is not a compose service. [`../CONTRIBUTING.md`](../CONTRIBUTING.md).
