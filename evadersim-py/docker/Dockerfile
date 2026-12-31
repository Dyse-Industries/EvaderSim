# syntax=docker/dockerfile:1
# Single multi-stage Dockerfile for EvaderSim. Build context: repository root.
# Stages: mavlink, ardupilot, gazebo, ros-base, companion, analysis-tools, analysis, dev.

ARG UBUNTU_BASE=ubuntu:24.04
ARG ROS_DISTRO=jazzy
# Multi-arch index digest of ros:jazzy-ros-base.
ARG ROS_BASE=ros:jazzy-ros-base@sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6
ARG MAVLINK_ROUTER_REF=42529d55b665e0a9a29e424e186f514c56c2e5b5
ARG ARDUPILOT_REPO=https://github.com/ArduPilot/ardupilot.git
ARG ARDUPILOT_REF=d9c5097c3d8333435712ffed86bca8ce00c4bb46
ARG FIRMWARE_TARGETS="rover copter"
ARG ARDUPILOT_GAZEBO_REF=f116b03552d05c8d0b0bed5ed67033a1183121d1


# mavlink: mavlink-routerd built from pinned tag v4.
FROM ${UBUNTU_BASE} AS mavlink

ARG DEBIAN_FRONTEND=noninteractive
ARG MAVLINK_ROUTER_REF

# Install build tools, clone mavlink-router at the pinned ref, build mavlink-routerd, and remove the source tree.
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update \
 && apt-get install -y --no-install-recommends \
        ca-certificates \
        g++ \
        git \
        meson \
        ninja-build \
        pkg-config \
 && git init /src \
 && git -C /src remote add origin https://github.com/mavlink-router/mavlink-router.git \
 && git -C /src fetch --depth 1 origin ${MAVLINK_ROUTER_REF} \
 && git -C /src checkout FETCH_HEAD \
 && git -C /src submodule update --init --recursive --depth 1 \
 && meson setup /src/build /src --buildtype=release -Dsystemdsystemunitdir=/usr/lib/systemd/system \
 && ninja -C /src/build src/mavlink-routerd \
 && install -m 0755 /src/build/src/mavlink-routerd /usr/local/bin/mavlink-routerd \
 && rm -rf /src


# ardupilot: ArduPilot SITL (Rover and Copter) from pinned commit.
FROM ${UBUNTU_BASE} AS ardupilot

ARG DEBIAN_FRONTEND=noninteractive
ARG ARDUPILOT_REPO
ARG ARDUPILOT_REF
ARG FIRMWARE_TARGETS

# Allow pip to install into Ubuntu's externally managed system Python without update checks.
ENV PIP_BREAK_SYSTEM_PACKAGES=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1

# Install ArduPilot build dependencies and the Python packages required by waf on Ubuntu 24.04.
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    --mount=type=cache,target=/root/.cache/pip \
    apt-get update \
 && apt-get install -y --no-install-recommends \
    build-essential \
    ca-certificates \
    ccache \
    g++ \
    git \
    libxml2-dev \
    libxslt1-dev \
    python3 \
    python3-dev \
    python3-pip \
    rsync \
 && pip install \
    dronecan \
    empy==3.3.4 \
    future \
    lxml \
    numpy \
    pexpect \
    pymavlink

# Shallow-clone ArduPilot and its submodules at the pinned commit.
RUN git config --global --add safe.directory /ardupilot \
   && git init /ardupilot \
   && git -C /ardupilot remote add origin ${ARDUPILOT_REPO} \
   && git -C /ardupilot fetch --depth 1 origin ${ARDUPILOT_REF} \
   && git -C /ardupilot checkout -B base FETCH_HEAD \
   && git -C /ardupilot submodule update --init --recursive --depth 1

# Configure waf for SITL and compile the requested firmware targets using a persistent ccache mount.
WORKDIR /ardupilot
RUN --mount=type=cache,target=/root/.ccache \
    ./waf configure --board sitl \
 && ./waf ${FIRMWARE_TARGETS}

# Expose ArduPilot autotest scripts on PATH.
ENV PATH=/ardupilot/Tools/autotest:$PATH


# gazebo: ArduPilot SITL binaries + Gazebo Harmonic + ardupilot_gazebo + evadersim-py.
FROM ${UBUNTU_BASE} AS gazebo

ARG DEBIAN_FRONTEND=noninteractive
ARG ARDUPILOT_GAZEBO_REF

# Allow pip to install into Ubuntu's externally managed system Python without update checks.
ENV PIP_BREAK_SYSTEM_PACKAGES=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1

# Add the OSRF Gazebo repository, install Gazebo Harmonic and runtime/build dependencies, and install OpenCV and pymavlink.
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    --mount=type=cache,target=/root/.cache/pip \
    apt-get update \
 && apt-get install -y --no-install-recommends ca-certificates curl git gnupg lsb-release \
 && curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
        -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
 && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
        > /etc/apt/sources.list.d/gazebo-stable.list \
 && apt-get update \
 && apt-get install -y --no-install-recommends \
        build-essential \
        cmake \
        cppzmq-dev \
        g++ \
        gstreamer1.0-gl \
        gstreamer1.0-libav \
        gstreamer1.0-plugins-bad \
        gz-harmonic \
        iproute2 \
        libegl1 \
        libgl1-mesa-dri \
        libgstreamer1.0-dev \
        libgstreamer-plugins-base1.0-dev \
        libgz-sim8-dev \
        libopencv-dev \
        libzmq3-dev \
        mesa-utils \
        python3-gz-msgs10 \
        python3-gz-transport13 \
        python3-pip \
        rapidjson-dev \
        xvfb \
 && pip install opencv-python-headless==5.1.0.95 pymavlink

# Copy only the compiled SITL binaries and default parameters from the ardupilot stage.
COPY --from=ardupilot /ardupilot/build/sitl/bin /ardupilot/build/sitl/bin
COPY --from=ardupilot /ardupilot/Tools/autotest/default_params /ardupilot/Tools/autotest/default_params

# Shallow-clone and build the ardupilot_gazebo plugin from the pinned commit.
RUN git init /opt/ardupilot_gazebo \
 && git -C /opt/ardupilot_gazebo remote add origin https://github.com/ArduPilot/ardupilot_gazebo.git \
 && git -C /opt/ardupilot_gazebo fetch --depth 1 origin ${ARDUPILOT_GAZEBO_REF} \
 && git -C /opt/ardupilot_gazebo checkout FETCH_HEAD \
 && cmake -S /opt/ardupilot_gazebo -B /opt/ardupilot_gazebo/build -DCMAKE_BUILD_TYPE=RelWithDebInfo \
 && cmake --build /opt/ardupilot_gazebo/build -j"$(nproc)"

# Copy rover/quad models into /opt/evader/models so Gazebo spawns the same assets as robot_description.
COPY evader-py/src/evader_py/assets/models /opt/evader/models

# Copy evadersim-py into /ws and install it in editable mode so bind mounts override it at runtime.
COPY evadersim-py /ws/evadersim-py
RUN --mount=type=cache,target=/root/.cache/pip \
    chmod -R a+rX /ws \
 && pip install -e /ws/evadersim-py

# Configure Gazebo version, plugin path, partition, and model/world resource paths.
ENV GZ_VERSION=harmonic \
    GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ardupilot_gazebo/build \
    GZ_PARTITION=evader \
    ROVER_DESCRIPTION_MODELS=/opt/evader/models \
    GZ_SIM_RESOURCE_PATH=/ws/evadersim-py/src/evadersim_py/assets/models:/opt/evader/models:/ws/evadersim-py/src/evadersim_py/assets/worlds:/opt/ardupilot_gazebo/models:/opt/ardupilot_gazebo/worlds \
    PYTHONUNBUFFERED=1


# ros-base: ROS 2 base + mavlink-routerd + third-party packages; no project source.
FROM ${ROS_BASE} AS ros-base

ARG DEBIAN_FRONTEND=noninteractive
ARG ROS_DISTRO

# Set ROS middleware, Python packaging behavior, unbuffered output, and the shared Gazebo partition.
ENV ROS_DISTRO=${ROS_DISTRO} \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    PYTHONUNBUFFERED=1 \
    GZ_PARTITION=evader

# Install ROS bridge, mavros extras, bag storage, and Python packaging tools, then fetch the egm96-5 geoid for mavros.
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update \
 && apt-get install -y --no-install-recommends \
        geographiclib-tools \
        python3-numpy \
        python3-pip \
        python3-setuptools \
        python3-wheel \
        ros-${ROS_DISTRO}-mavros-extras \
        ros-${ROS_DISTRO}-ros-gz-bridge \
        ros-${ROS_DISTRO}-foxglove-bridge \
        ros-${ROS_DISTRO}-rosbag2-storage-mcap \
 && geographiclib-get-geoids egm96-5

# Copy the compiled mavlink-routerd binary from the mavlink build stage.
COPY --from=mavlink /usr/local/bin/mavlink-routerd /usr/local/bin/mavlink-routerd

# Install pymavlink before copying repo source so code edits do not invalidate it (xacro is in evader-py[companion]).
RUN --mount=type=cache,target=/root/.cache/pip \
    pip install --ignore-installed pymavlink


# companion: ros-base + /opt/evader colcon workspace + entrypoint.
FROM ros-base AS companion

# Copy evader-py and install it in editable mode with its companion extras.
COPY evader-py /ws/evader-py
RUN --mount=type=cache,target=/root/.cache/pip \
    chmod -R a+rX /ws/evader-py \
 && pip install --ignore-installed -e '/ws/evader-py[companion]'

# Copy evadersim-py and install it in editable mode (needed until scenario_runner moves into evader_ros).
COPY evadersim-py /ws/evadersim-py
RUN --mount=type=cache,target=/root/.cache/pip \
    chmod -R a+rX /ws/evadersim-py \
 && pip install --ignore-installed -e /ws/evadersim-py

# Copy ROS packages and build /opt/evader with colcon symlink-install.
COPY ros/src /ws/ros/src
RUN chmod -R a+rX /ws/ros \
 && . "/opt/ros/${ROS_DISTRO}/setup.sh" \
 && colcon --log-base /dev/null build --merge-install --symlink-install \
        --base-paths /ws/ros/src --build-base /opt/evader/build --install-base /opt/evader \
        --cmake-args -DCMAKE_BUILD_TYPE=Release

# Generate ros.pth directly from the sourced /opt/evader PYTHONPATH so system Python resolves all ROS packages.
RUN . /opt/evader/setup.sh \
 && echo "$PYTHONPATH" | tr ':' '\n' | grep -v '^$' > /usr/lib/python3/dist-packages/ros.pth

# Run the test suite on localhost discovery during the build to reject broken companion images.
COPY pytest.ini conftest.py /ws/
RUN . /opt/evader/setup.sh \
 && cd /ws \
 && ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1 \
    python3 -m pytest -p no:cacheprovider

# Source the ROS/Evader workspace on every container start before execing the command.
WORKDIR /ws
ENTRYPOINT ["/bin/bash", "-c", "source /opt/evader/setup.bash && exec \"$@\"", "--"]
CMD ["bash"]


# analysis-tools: IDE, git, and LaTeX packages; no project source, so code edits keep it cached.
FROM ros-base AS analysis-tools

ARG DEBIAN_FRONTEND=noninteractive

# Install IDE, git, and LaTeX tools.
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update \
 && apt-get install -y --no-install-recommends \
        curl git latexmk lmodern pandoc vim \
        texlive-fonts-recommended texlive-latex-extra \
        texlive-plain-generic texlive-publishers texlive-xetex \
 && git config --system --add safe.directory /ws


# analysis: analysis-tools + the built companion workspace + Jupyter + host user (no sudo).
FROM analysis-tools AS analysis

ARG USERNAME=root
ARG USER_UID=0
ARG USER_GID=0

# Configure Jupyter, exported user name, and ROS prefix/library paths for IDEs such as PyCharm.
ENV JUPYTER_CONFIG_DIR=/usr/local/etc/jupyter \
    USER=${USERNAME} \
    AMENT_PREFIX_PATH=/opt/evader:/opt/ros/${ROS_DISTRO} \
    LD_LIBRARY_PATH=/opt/evader/lib:/opt/ros/${ROS_DISTRO}/lib

# Copy the built workspace and its Python packages from the companion stage.
COPY --from=companion /usr/local /usr/local
COPY --from=companion /usr/lib/python3/dist-packages/ros.pth /usr/lib/python3/dist-packages/ros.pth
COPY --from=companion /ws /ws
COPY --from=companion /opt/evader /opt/evader

# Add analysis Python packages and ruff, and prepare writable-free Jupyter directories.
RUN --mount=type=cache,target=/root/.cache/pip \
    pip install --ignore-installed \
        -e '/ws/evader-py[analysis]' jupyterlab-branding-extension 'ruff==0.17.6' \
 && mkdir -p /usr/local/etc/jupyter \
 && touch /usr/local/etc/jupyter/migrated \
 && chmod -R a+rX /usr/local/etc/jupyter /usr/local/share/jupyter

WORKDIR /ws
ENTRYPOINT ["/bin/bash", "-c", "source /opt/evader/setup.bash && exec \"$@\"", "--"]

# Create the host-matching non-root user and chown /opt/evader when USER_UID is non-zero.
RUN if [ "$USER_UID" != 0 ]; then \
      if id -u "$USER_UID" >/dev/null 2>&1; then userdel "$(id -un "$USER_UID")"; fi \
      && if ! getent group "$USER_GID" >/dev/null; then groupadd --gid "$USER_GID" "$USERNAME"; fi \
      && useradd --uid "$USER_UID" --gid "$USER_GID" --create-home --shell /bin/bash --badname "$USERNAME" \
      && chown -R "${USER_UID}:${USER_GID}" /opt/evader; \
    fi

# Switch to the configured user and source /opt/evader/setup.bash in interactive shells.
USER ${USERNAME}
RUN echo 'source /opt/evader/setup.bash' >> ~/.bashrc

CMD ["bash"]


# dev: analysis + passwordless sudo for interactive IDE/developer sessions.
FROM analysis AS dev

USER root
ARG DEBIAN_FRONTEND=noninteractive
ARG USERNAME=root
ARG USER_UID=0

# Install sudo and grant passwordless sudo when running as a non-root user.
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    if [ "$USER_UID" != 0 ]; then \
      apt-get update && apt-get install -y --no-install-recommends sudo \
      && printf '%s ALL=(root) NOPASSWD:ALL\n' "$USERNAME" > "/etc/sudoers.d/$USERNAME" \
      && chmod 0440 "/etc/sudoers.d/$USERNAME"; \
    fi

USER ${USERNAME}
CMD ["bash"]
