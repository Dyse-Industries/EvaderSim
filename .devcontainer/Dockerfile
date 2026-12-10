# Editor image for completions and doc pop-ups. Not a compose service.
# Base: evader-companion:dev (ROS 2 Jazzy, the workspace install, evader-py).
#
# The companion entrypoint sources the ROS setup files and reinstalls evader-py.
# This image clears that entrypoint. Cursor starts its language server with
# docker exec, which inherits ENV from the image, not variables a shell sourced
# before exec. The values below are that entrypoint's environment
# (`docker run --rm evader-companion:dev printenv`). PYTHONPATH is not set
# here: the dev container prepends the mounted source tree, which this image
# does not have.
#
# LD_LIBRARY_PATH names aarch64-linux-gnu because that is what this companion
# image printed. Recapture printenv when the companion environment changes.
#
# Keep the companion image user (evadersim bakes host uid/gid). Do not retarget
# USER from localEnv:USER: that variable is unset inside the container, so a
# rebuild-from-container would pass an empty remoteUser and fail to attach.

FROM evader-companion:dev

# Stay on the companion USER. Root uses apt directly; the host user has sudo.
RUN if [ "$(id -u)" -eq 0 ]; then \
      apt-get update \
   && apt-get install -y --no-install-recommends git \
   && rm -rf /var/lib/apt/lists/*; \
    else \
      sudo apt-get update \
   && sudo apt-get install -y --no-install-recommends git \
   && sudo rm -rf /var/lib/apt/lists/*; \
    fi

# Gazebo Python bindings for evadersim-py (gz.msgs10, gz.transport13). Editor only.
RUN if [ "$(id -u)" -eq 0 ]; then S=; else S=sudo; fi \
  && $S apt-get update \
  && $S apt-get install -y --no-install-recommends curl gnupg lsb-release \
  && curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
      | $S tee /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg >/dev/null \
  && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
      | $S tee /etc/apt/sources.list.d/gazebo-stable.list >/dev/null \
  && $S apt-get update \
  && $S apt-get install -y --no-install-recommends python3-gz-msgs10 python3-gz-transport13 \
  && $S rm -rf /var/lib/apt/lists/* \
  && /opt/.venv/bin/pip install --no-cache-dir pymavlink

ENV AMENT_PREFIX_PATH=/opt/evader:/opt/ros/jazzy \
    CMAKE_PREFIX_PATH=/opt/evader \
    COLCON_PREFIX_PATH=/opt/evader \
    LD_LIBRARY_PATH=/opt/evader/lib:/opt/ros/jazzy/lib/aarch64-linux-gnu:/opt/ros/jazzy/lib \
    PATH=/opt/ros/jazzy/bin:/opt/.venv/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
    ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \
    ROS_DISTRO=jazzy \
    ROS_PYTHON_VERSION=3 \
    ROS_VERSION=2

ENTRYPOINT []
CMD ["bash"]
