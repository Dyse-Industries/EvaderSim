# Companion ROS 2 workspace

ROS 2 Jazzy workspace for the UAV companion computer. One image, `evadersim-companion`, runs in the simulation and on the Raspberry Pi 5; the two differ only by the config file passed at launch (`config:=sim` or `config:=field`). Node design: `../documentation/companion_ros2_proposal.md`.

## Layout

| Path | Contents |
| :--- | :--- |
| `src/evadersim_interfaces/` | Messages `BeaconObservation`, `TrackStatus`; action `HoverAt` |
| `src/evadersim_bringup/` | `launch/companion.launch.py`, `config/{sim,field}.yaml` |
| `src/evadersim_perception/` | `beacon_detector`: IR beacon blobs and PnP pose from the bore IR camera |
| `src/evadersim_estimation/` | `ugv_estimator`: the car's position and heading in the map frame |
| `src/evadersim_planning/` | `uav_goal_server`: the `HoverAt` action, flown through mavros |
| `docker/Dockerfile` | `companion` target: ROS 2 Jazzy base, mavros, mavlink-router (pinned), OpenCV, the built workspace in `/opt/evadersim`, and `evader-py` installed with the apt NumPy |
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
