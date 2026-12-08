# Simulation images.
#
#   sitl      ArduPilot SITL, Rover and Copter, from a pinned commit.
#   gazebo    sitl plus Gazebo Harmonic and the ardupilot_gazebo plugin.
#   bridge    ROS 2 Jazzy ros_gz_bridge for /clock. This image has no Gazebo.
#   harness   Test image: companion plus Gazebo client and pymavlink (runs evadersim_py).
#   analysis  Host post-run tools (mcap reader). Not the companion; may see truth.

FROM ubuntu:24.04 AS sitl

ARG DEBIAN_FRONTEND=noninteractive
# Commit of the local ~/ardupilot checkout (Rover 4.5.7 / Plane-4.5).
ARG ARDUPILOT_REPO=https://github.com/ArduPilot/ardupilot.git
ARG ARDUPILOT_REF=5ddc3da537c569fbffc91fb2e70260e1ee7f61cd

RUN apt-get update \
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
        python3-venv \
        rsync \
 && rm -rf /var/lib/apt/lists/*

# waf does not run on Ubuntu 24.04's Python without these. This is not the
# companion interpreter; that venv is built in ros/docker/Dockerfile.
RUN python3 -m venv --system-site-packages /opt/venv
ENV PATH=/opt/venv/bin:$PATH
RUN pip install --no-cache-dir \
        dronecan \
        empy==3.3.4 \
        future \
        lxml \
        numpy \
        pexpect \
        pymavlink

RUN git config --global --add safe.directory '*' \
 && git init /ardupilot \
 && git -C /ardupilot remote add origin ${ARDUPILOT_REPO} \
 && git -C /ardupilot fetch --depth 1 origin ${ARDUPILOT_REF} \
 && git -C /ardupilot checkout FETCH_HEAD \
 && git -C /ardupilot submodule update --init --recursive --depth 1

WORKDIR /ardupilot
RUN ./waf configure --board sitl \
 && ./waf rover copter \
 && rm -rf build/sitl/ArduCopter build/sitl/Rover build/sitl/libraries/*.o

ENV PATH=/ardupilot/Tools/autotest:$PATH


FROM sitl AS gazebo

ARG DEBIAN_FRONTEND=noninteractive
ARG ARDUPILOT_GAZEBO_REF=f116b03552d05c8d0b0bed5ed67033a1183121d1

RUN apt-get update \
 && apt-get install -y --no-install-recommends curl gnupg lsb-release \
 && curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
        -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
 && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
        > /etc/apt/sources.list.d/gazebo-stable.list \
 && apt-get update \
 && apt-get install -y --no-install-recommends \
        cmake \
        cppzmq-dev \
        gstreamer1.0-gl \
        gstreamer1.0-libav \
        gstreamer1.0-plugins-bad \
        gz-harmonic \
        iproute2 \
        libegl1 \
        libgl1-mesa-dri \
        libgstreamer-plugins-base1.0-dev \
        libgstreamer1.0-dev \
        libgz-sim8-dev \
        libopencv-dev \
        libzmq3-dev \
        mesa-utils \
        python3-gz-msgs10 \
        python3-gz-transport13 \
        rapidjson-dev \
        xvfb \
 && rm -rf /var/lib/apt/lists/*

# Same OpenCV as the companion (evader-py/pyproject.toml).
RUN pip install --no-cache-dir opencv-python-headless==5.1.0.95

RUN git init /opt/ardupilot_gazebo \
 && git -C /opt/ardupilot_gazebo remote add origin https://github.com/ArduPilot/ardupilot_gazebo.git \
 && git -C /opt/ardupilot_gazebo fetch --depth 1 origin ${ARDUPILOT_GAZEBO_REF} \
 && git -C /opt/ardupilot_gazebo checkout FETCH_HEAD \
 && cmake -S /opt/ardupilot_gazebo -B /opt/ardupilot_gazebo/build -DCMAKE_BUILD_TYPE=RelWithDebInfo \
 && cmake --build /opt/ardupilot_gazebo/build -j"$(nproc)"

ENV GZ_VERSION=harmonic \
    GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ardupilot_gazebo/build \
    GZ_SIM_RESOURCE_PATH=/sim/assets/models:/description/models:/sim/assets/worlds:/opt/ardupilot_gazebo/models:/opt/ardupilot_gazebo/worlds


# Same base digest as the companion image.
FROM ros:jazzy-ros-base@sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6 AS bridge

ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update \
 && apt-get install -y --no-install-recommends ros-jazzy-ros-gz-bridge \
 && rm -rf /var/lib/apt/lists/*

ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp


# Test image. The field companion image stays without Gazebo or pymavlink.
# This layer adds the Gazebo client and pymavlink so one process can spawn the car,
# hold serial 0, and talk to the companion. It runs as root: Gazebo transport from
# another container is root-only. Compose sets Fast DDS to UDP so that still reaches
# the companion.
FROM evader-companion:dev AS harness

USER root
ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update \
 && apt-get install -y --no-install-recommends curl gnupg lsb-release \
 && curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
        -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
 && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
        > /etc/apt/sources.list.d/gazebo-stable.list \
 && apt-get update \
 && apt-get install -y --no-install-recommends gz-harmonic \
 && rm -rf /var/lib/apt/lists/*

RUN /opt/.venv/bin/pip install --no-cache-dir pymavlink pyyaml

# Companion leaves ENV USER=<build USERNAME>. gz-transport's default partition is
# "<hostname>:<user>"; clear that so compose GZ_PARTITION=evader is the only key.
ENV USER=root \
    GZ_VERSION=harmonic \
    GZ_PARTITION=evader \
    GZ_SIM_RESOURCE_PATH=/sim/assets/models:/description/models:/sim/assets/worlds \
    FASTDDS_BUILTIN_TRANSPORTS=UDPv4


# Post-run analysis. Mounts sim/results and evader-py at runtime. No Gazebo, no ROS DDS.
# Pins match evader-py core + analyze extras used by host.analyze / pool / simulate / grade.
FROM ubuntu:24.04 AS analysis

ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
        ca-certificates \
        python3 \
        python3-pip \
        python3-venv \
 && rm -rf /var/lib/apt/lists/*

# Keep in sync with evader-py core + [analyze] extras (pyproject.toml).
RUN python3 -m venv /opt/venv \
 && /opt/venv/bin/pip install --no-cache-dir \
        "numpy==2.5.5" \
        "opencv-python-headless==5.1.0.95" \
        "pyyaml==6.0.2" \
        "mcap==1.7.0" \
        "mcap-ros2-support==0.7.0"

ENV VIRTUAL_ENV=/opt/venv \
    PATH="/opt/venv/bin:${PATH}" \
    PYTHONPATH=/opt/evader-py/src \
    PYTHONUNBUFFERED=1

WORKDIR /sim
CMD ["/sim/analysis/run.sh"]
