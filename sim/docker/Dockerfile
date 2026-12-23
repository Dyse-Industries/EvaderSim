# evader:gazebo. ArduPilot 4.7+ SITL, Gazebo Harmonic, and the shared Python packages.
#
#   sitl      ArduPilot 4.7.3 SITL (Rover and Copter), from the pinned commit.
#   gazebo    sitl plus Gazebo Harmonic, ardupilot_gazebo, and the Python packages.

FROM ubuntu:24.04 AS sitl

ARG DEBIAN_FRONTEND=noninteractive
# Copter-4.7.3 / Rover-4.7.3 (kept in sync with firmware/ardupilot.lock).
ARG ARDUPILOT_REPO=https://github.com/Dyse-Industries/ardupilot.git
ARG ARDUPILOT_REF=63841147ce29107121c126f03e541c355b178d40
ARG FIRMWARE_TARGETS="rover copter"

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

# waf does not run on Ubuntu 24.04's Python without these. The sim runs this venv's python.
RUN python3 -m venv --system-site-packages /opt/.venv
ENV VIRTUAL_ENV=/opt/.venv \
    PATH=/opt/.venv/bin:$PATH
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
 && git -C /ardupilot checkout -B base FETCH_HEAD \
 && git -C /ardupilot submodule update --init --recursive --depth 1

WORKDIR /ardupilot
RUN ./waf configure --board sitl \
 && ./waf ${FIRMWARE_TARGETS}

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
        libgstreamer1.0-dev \
        libgstreamer-plugins-base1.0-dev \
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
# Rover and quad models: Gazebo spawns the same files the companion's robot_description reads.
COPY ros/src/evader_description/models /opt/evader/share/evader_description/models

# The sim runs only evadersim_py.gz. Editable from /src, like the ROS image; compose mounts
# the host tree there, so assets resolve under /src/evadersim-py.
COPY evadersim-py /src/evadersim-py
RUN chmod -R a+rX /src \
 && pip install --no-cache-dir -e /src/evadersim-py

ENV GZ_VERSION=harmonic \
    GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ardupilot_gazebo/build \
    GZ_PARTITION=evader \
    ROVER_DESCRIPTION_MODELS=/opt/evader/share/evader_description/models \
    GZ_SIM_RESOURCE_PATH=/src/evadersim-py/src/evadersim_py/assets/models:/opt/evader/share/evader_description/models:/src/evadersim-py/src/evadersim_py/assets/worlds:/opt/ardupilot_gazebo/models:/opt/ardupilot_gazebo/worlds \
    PYTHONUNBUFFERED=1
