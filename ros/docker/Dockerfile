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
        python3-numpy \
        python3-pip \
        python3-setuptools \
        python3-wheel \
        ros-jazzy-cv-bridge \
        ros-jazzy-foxglove-bridge \
        ros-jazzy-joint-state-publisher \
        ros-jazzy-mavros \
        ros-jazzy-mavros-extras \
        ros-jazzy-mavros-msgs \
        ros-jazzy-rmw-cyclonedds-cpp \
        ros-jazzy-robot-state-publisher \
        ros-jazzy-ros-gz-bridge \
        ros-jazzy-rosbag2-storage-mcap \
        ros-jazzy-tf2-ros-py \
        ros-jazzy-vision-msgs \
        ros-jazzy-visualization-msgs \
 && rm -rf /var/lib/apt/lists/*

# mavros exits at startup without this geoid.
RUN geographiclib-get-geoids egm96-5

COPY --from=mavlink-router /usr/local/bin/mavlink-routerd /usr/local/bin/mavlink-routerd

# Debian marks the system Python as externally managed; PIP_BREAK_SYSTEM_PACKAGES
# lets pip install anyway. pip writes /usr/local/lib/python3.12/dist-packages,
# which is ahead of apt's /usr/lib/python3/dist-packages, so evader-py's pinned
# NumPy and OpenCV win. OpenCV comes from pip: Ubuntu 24.04 ships 4.6, whose
# solveP3P misses the beacon points (4.13 or newer is needed).
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    GZ_PARTITION=evader

# Editable installs. /src holds the image's copy; the sim mounts the host tree there.
COPY evader-py /src/evader-py
COPY evadersim-py /src/evadersim-py
RUN chmod -R a+rX /src \
 && pip install --no-cache-dir --ignore-installed \
       -e '/src/evader-py[companion]' -e /src/evadersim-py 'xacro==2.1.2' pymavlink

# Symlink install: a node imports /ws/build, which links at /ws/src. The sim
# mounts the host tree on /ws/src, so the next start of that process imports
# the edit. Generated interfaces stay in /ws/build until the next image build.
COPY ros/src /ws/src
RUN chmod -R a+rX /ws/src \
 && . /opt/ros/jazzy/setup.sh \
       && cd /ws \
       && colcon build --merge-install --symlink-install --install-base /opt/evader \
              --cmake-args -DCMAKE_BUILD_TYPE=Release

# The image is not built unless the test suite passes. /test has the repository's
# layout (pytest.ini, conftest.py, and links to this image's evader-py, evadersim-py and
# ros/src), so bare pytest collects what it collects in any ROS container. Discovery
# stays on localhost. test_compose_service_invariants reads evadersim-py/docker/compose.yaml, which is
# not in the image; the host run covers it.
COPY pytest.ini conftest.py /test/
RUN mkdir -p /test/ros \
 && ln -s /src/evader-py /src/evadersim-py /test/ \
 && ln -s /ws/src /test/ros/src \
 && . /opt/evader/setup.sh \
 && cd /test \
 && ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1 \
    python3 -m pytest -p no:cacheprovider \
 && rm -rf /test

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
      && chown -R "$USER_UID:$USER_GID" /opt/evader /ws/build /ws/log \
      && rm -rf /var/lib/apt/lists/*; \
    fi

COPY ros/docker/entrypoint.sh /entrypoint.sh
COPY ros/docker/companion-healthy /usr/local/bin/companion-healthy
RUN chmod +x /entrypoint.sh /usr/local/bin/companion-healthy
RUN chmod -R a+rX /src /ws/src

USER ${USERNAME}
# Docker USER does not export USER. The ide image and rebuild-from-container
# need it in the environment so localEnv:USER is non-empty when inherited.
ENV USER=${USERNAME}
WORKDIR /ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]


# Slim headless companion image for constrained ARM64 targets (e.g. Arduino UNO Q
# in companion_hitl mode). Keeps foxglove_bridge; omits ros_gz_bridge,
# rosbag2-mcap, mavros-extras, evadersim-py, and pytest.
FROM ${ROS_BASE} AS companion-headless

ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
        geographiclib-tools \
        python3-numpy \
        python3-pip \
        python3-setuptools \
        python3-wheel \
        ros-jazzy-cv-bridge \
        ros-jazzy-foxglove-bridge \
        ros-jazzy-joint-state-publisher \
        ros-jazzy-mavros \
        ros-jazzy-mavros-msgs \
        ros-jazzy-rmw-cyclonedds-cpp \
        ros-jazzy-robot-state-publisher \
        ros-jazzy-tf2-ros-py \
        ros-jazzy-vision-msgs \
        ros-jazzy-visualization-msgs \
 && rm -rf /var/lib/apt/lists/*

# mavros exits at startup without this geoid.
RUN geographiclib-get-geoids egm96-5

COPY --from=mavlink-router /usr/local/bin/mavlink-routerd /usr/local/bin/mavlink-routerd

ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1

COPY evader-py /src/evader-py
RUN chmod -R a+rX /src \
 && pip install --no-cache-dir --ignore-installed \
       -e /src/evader-py pymavlink

COPY ros/src /ws/src
RUN chmod -R a+rX /ws/src \
 && . /opt/ros/jazzy/setup.sh \
 && cd /ws \
 && colcon build --merge-install --symlink-install --install-base /opt/evader \
        --packages-ignore evader_operator \
        --cmake-args -DCMAKE_BUILD_TYPE=Release

COPY ros/docker/entrypoint.sh /entrypoint.sh
COPY ros/docker/companion-healthy /usr/local/bin/companion-healthy
RUN chmod +x /entrypoint.sh /usr/local/bin/companion-healthy \
 && chmod -R a+rX /src /ws/src

WORKDIR /ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
