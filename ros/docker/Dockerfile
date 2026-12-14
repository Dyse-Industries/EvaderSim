# Companion image: ROS 2 Jazzy, mavros, mavlink-router, the EvaderSim workspace,
# and evader-py. The same image runs in the simulation and on the Raspberry Pi 5
# (linux/amd64 and linux/arm64). Build context: the repository root.

# Multi-arch index digest of ros:jazzy-ros-base.
ARG ROS_BASE=ros:jazzy-ros-base@sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6


FROM ${ROS_BASE} AS mavlink-router

ARG DEBIAN_FRONTEND=noninteractive
# Tag v4.
ARG MAVLINK_ROUTER_REF=42529d55b665e0a9a29e424e186f514c56c2e5b5

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
        ca-certificates \
        g++ \
        git \
        meson \
        ninja-build \
        pkg-config \
 && rm -rf /var/lib/apt/lists/*

RUN git init /src \
 && git -C /src remote add origin https://github.com/mavlink-router/mavlink-router.git \
 && git -C /src fetch --depth 1 origin ${MAVLINK_ROUTER_REF} \
 && git -C /src checkout FETCH_HEAD \
 && git -C /src submodule update --init --recursive --depth 1 \
 && meson setup /src/build /src --buildtype=release -Dsystemdsystemunitdir=/usr/lib/systemd/system \
 && ninja -C /src/build src/mavlink-routerd \
 && install -m 0755 /src/build/src/mavlink-routerd /usr/local/bin/mavlink-routerd


FROM ${ROS_BASE} AS companion

ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
        geographiclib-tools \
        libxcb-xinerama0 \
        python3-numpy \
        python3-pip \
        python3-setuptools \
        python3-venv \
        python3-wheel \
        ros-jazzy-cv-bridge \
        ros-jazzy-foxglove-bridge \
        ros-jazzy-joint-state-publisher \
        ros-jazzy-mavros \
        ros-jazzy-mavros-msgs \
        ros-jazzy-robot-state-publisher \
        ros-jazzy-ros-gz-bridge \
        ros-jazzy-rosbag2-storage-mcap \
        ros-jazzy-rqt \
        ros-jazzy-rqt-common-plugins \
        ros-jazzy-rqt-graph \
        ros-jazzy-rqt-image-view \
        ros-jazzy-rqt-plot \
        ros-jazzy-rqt-tf-tree \
        ros-jazzy-rqt-topic \
        ros-jazzy-tf2-ros-py \
        ros-jazzy-vision-msgs \
        ros-jazzy-visualization-msgs \
        x11-apps \
 && rm -rf /var/lib/apt/lists/*

# mavros exits at startup without this geoid.
RUN geographiclib-get-geoids egm96-5

COPY --from=mavlink-router /usr/local/bin/mavlink-routerd /usr/local/bin/mavlink-routerd

# Debian marks the system Python as externally managed. The companion
# interpreter is this venv. rclpy comes from the ROS setup the entrypoint
# sources. --system-site-packages keeps the apt modules on the path; the
# venv's numpy and cv2 come first.
# OpenCV comes from pip, not apt: Ubuntu 24.04 ships 4.6, whose solveP3P misses
# the beacon points (4.13 or newer is needed).
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    GZ_PARTITION=evader \
    VIRTUAL_ENV=/opt/.venv \
    PATH="/opt/.venv/bin:${PATH}" \
    COLCON_DEFAULTS_FILE=/etc/colcon/defaults.yaml

# colcon has no venv flag. It stamps console scripts with sys.executable of
# the process that runs it, and /usr/bin/colcon is system Python. The shim
# makes `colcon` on PATH run as this venv, so those scripts are
# #!/opt/.venv/bin/python. COLCON_DEFAULTS_FILE passes that interpreter to
# CMake packages as Python3_EXECUTABLE.
COPY evader-py /tmp/evader-py
COPY sim/evadersim-py /tmp/evadersim-py
RUN python3 -m venv --system-site-packages /opt/.venv \
 && /opt/.venv/bin/pip install --no-cache-dir \
        '/tmp/evader-py[test]' /tmp/evadersim-py 'xacro==2.1.2' \
 && printf '%s\n' '#!/bin/sh' 'exec /opt/.venv/bin/python -m colcon "$@"' \
        > /opt/.venv/bin/colcon \
 && chmod 755 /opt/.venv/bin/colcon \
 && mkdir -p /etc/colcon \
 && printf '%s\n' \
        'build:' \
        '  cmake-args:' \
        '    - -DPython3_EXECUTABLE=/opt/.venv/bin/python' \
        > /etc/colcon/defaults.yaml \
 && /opt/.venv/bin/python - <<'PY'
import os
from pathlib import Path
import evadersim_py
src = Path(evadersim_py.__file__).resolve().parent / "assets"
os.makedirs("/opt/evadersim", exist_ok=True)
link = Path("/opt/evadersim/assets")
if link.is_symlink() or link.exists():
    link.unlink()
link.symlink_to(src, target_is_directory=True)
PY
RUN rm -rf /tmp/evader-py /tmp/evadersim-py

# Symlink install: a node imports /ws/build, which links at /ws/src. The sim
# mounts the host tree on /ws/src, so the next start of that process imports
# the edit. Generated interfaces stay in /ws/build until the next image build.
COPY ros/src /ws/src
RUN . /opt/ros/jazzy/setup.sh \
 && cd /ws \
 && colcon build --merge-install --symlink-install --install-base /opt/evader \
        --cmake-args -DCMAKE_BUILD_TYPE=Release \
        -DPython3_EXECUTABLE=/opt/.venv/bin/python \
 && rm -rf /ws/log

# Host uid and gid, from the sim build. Unset stays root, which is the field image.
ARG USERNAME=root
ARG USER_UID=0
ARG USER_GID=0

RUN if [ "$USER_UID" != 0 ]; then \
      if id -u "$USER_UID" >/dev/null 2>&1; then userdel "$(id -un "$USER_UID")"; fi \
      && if ! getent group "$USER_GID" >/dev/null; then groupadd --gid "$USER_GID" "$USERNAME"; fi \
      && useradd --uid "$USER_UID" --gid "$USER_GID" --create-home --shell /bin/bash --badname "$USERNAME" \
      && apt-get update \
      && apt-get install -y --no-install-recommends sudo \
      && printf '%s ALL=(root) NOPASSWD:ALL\n' "$USERNAME" > "/etc/sudoers.d/$USERNAME" \
      && chmod 0440 "/etc/sudoers.d/$USERNAME" \
      && chown -R "$USER_UID:$USER_GID" /opt/.venv /opt/evader \
      && rm -rf /var/lib/apt/lists/*; \
    fi

COPY ros/docker/entrypoint.sh /entrypoint.sh
COPY ros/docker/companion-healthy /usr/local/bin/companion-healthy
RUN chmod +x /entrypoint.sh /usr/local/bin/companion-healthy

USER ${USERNAME}
# Docker USER does not export USER. The ide image and rebuild-from-container
# need it in the environment so localEnv:USER is non-empty when inherited.
ENV USER=${USERNAME}
WORKDIR /ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
