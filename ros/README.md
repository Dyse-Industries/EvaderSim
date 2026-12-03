# Companion ROS 2 workspace

ROS 2 Jazzy workspace for the UAV companion computer. One image, `evadersim-companion`, runs in the simulation and on the Raspberry Pi 5; the two differ only by the config file passed at launch (`config:=sim` or `config:=field`). Node design: `../documentation/companion_ros2_proposal.md`.

## Layout

| Path | Contents |
| :--- | :--- |
| `src/evadersim_interfaces/` | Messages: `BeaconObservation`, `TrackStatus`, `Obstacle`, `ObstacleArray`, `TrajectoryPoint`, `Trajectory` |
| `src/evadersim_bringup/` | `launch/companion.launch.py`, `config/{sim,field}.yaml` |
| `docker/Dockerfile` | `companion` target: ROS 2 Jazzy base, mavros, mavlink-router (pinned), OpenCV, the built workspace in `/opt/evadersim` |
| `compose.yaml` | `companion` (image as built) and `dev` (mounts `src/` for rebuilds) |

## Build

Run from this `ros/` directory.

```bash
docker compose build companion
docker compose run --rm companion ros2 interface list | grep evadersim
docker compose run --rm companion ros2 launch evadersim_bringup companion.launch.py config:=sim
```

On an Apple Silicon Mac, `docker compose build` produces linux/arm64, the Pi 5 architecture. Both architectures in one tag:

```bash
docker buildx build --platform linux/amd64,linux/arm64 -f docker/Dockerfile --target companion -t evadersim-companion:dev .
```

## Development loop

```bash
docker compose run --rm dev colcon build --merge-install
docker compose run --rm dev bash    # sources /ws/install on top of the image
```
