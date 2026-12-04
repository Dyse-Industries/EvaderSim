# Companion image

`Dockerfile` target `companion`: ROS 2 Jazzy, mavros, mavlink-router, the built `ros/src` workspace, and `evader-py` with its pinned NumPy and OpenCV. `entrypoint.sh` reinstalls a mounted `/opt/evader-py` so a source edit is what the nodes import.

Build commands are in [`../README.md`](../README.md#build). What the image starts is [`../../documentation/companion.md`](../../documentation/companion.md).
