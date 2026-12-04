# Companion ROS 2 workspace

ROS 2 Jazzy workspace for the UAV companion computer. One image, `evadersim-companion`, runs in the simulation and on the Raspberry Pi 5; the two differ only by the config file passed at launch (`config:=sim` or `config:=field`). Node by node: [`../documentation/companion.md`](../documentation/companion.md).

## Layout

| Path | Contents |
| :--- | :--- |
| `src/evadersim_interfaces/` | Messages `BeaconObservation`, `TrackStatus`, `ModelParam` (defined, not published yet); actions `HoverAt`, `FollowCar` |
| `src/evadersim_bringup/` | `launch/companion.launch.py`, `config/{sim,field}.yaml`, `config/mavros/`, `config/mavlink-router/`, `config/mounts/sim.yaml` (field mounts unmeasured) |
| `src/evadersim_perception/` | `beacon_detector`: IR beacon blobs and pose from the bore IR camera; `beacon.py` is the solver |
| `src/evadersim_estimation/` | `ugv_estimator`: one beacon fix per message on `/ugv/odom`, and `/ugv/track_status`. Does not call the filter yet |
| `src/evadersim_planning/` | `uav_goal_server`: the `HoverAt` and `FollowCar` actions. `uav_position_controller`: always-on follow, publishes the same velocity setpoint |
| `docker/Dockerfile` | `companion` target: ROS 2 Jazzy base, mavros, mavlink-router (pinned), the built workspace in `/opt/evadersim`, and `evader-py` in `/opt/.venv` with its pinned NumPy and OpenCV |
| `compose.yaml` | `companion` (image as built) and `dev` (mounts `src/` for rebuilds) |

## Build

Run from this `ros/` directory. The image context is the repository root, so the build can install `../evader-py`.

```bash
docker compose build companion
docker compose run --rm companion ros2 interface list | grep evadersim
docker compose run --rm companion ros2 launch evadersim_bringup companion.launch.py config:=sim
```

On an Apple Silicon Mac, `docker compose build` produces linux/arm64, the Pi 5 architecture. Both architectures in one tag:

```bash
docker buildx build --platform linux/amd64,linux/arm64 -f docker/Dockerfile --target companion -t evadersim-companion:dev ..
```

## Development loop

```bash
docker compose run --rm dev colcon build --merge-install
docker compose run --rm dev bash    # sources /ws/install on top of the image
```
