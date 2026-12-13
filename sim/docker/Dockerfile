# evader:gazebo. ArduPilot SITL, Gazebo Harmonic, and the shared Python packages.
#
#   sitl      ArduPilot SITL, Rover and Copter, from a pinned commit.
#   gazebo    sitl plus Gazebo Harmonic, ardupilot_gazebo, and the Python packages.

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

# waf does not run on Ubuntu 24.04's Python without these.
# Same interpreter path as the ROS image.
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

COPY evader-py /tmp/evader-py
COPY sim/evadersim-py /tmp/evadersim-py
COPY ros/src/evader_guidance /tmp/evader_guidance
COPY ros/src/evader_estimation /tmp/evader_estimation
COPY ros/src/evader_perception /tmp/evader_perception
COPY ros/src/evader_operator /tmp/evader_operator
COPY ros/src/evader_interfaces /tmp/evader_interfaces
COPY ros/src/evader_description/models /opt/evader/share/evader_description/models
RUN pip install --no-cache-dir \
        /tmp/evader-py \
        /tmp/evadersim-py \
        /tmp/evader_guidance \
        /tmp/evader_estimation \
        /tmp/evader_perception \
        /tmp/evader_operator \
        /tmp/evader_interfaces \
 && python - <<'PY'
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
RUN rm -rf /tmp/evader-py /tmp/evadersim-py /tmp/evader_guidance /tmp/evader_estimation \
        /tmp/evader_perception /tmp/evader_operator /tmp/evader_interfaces

ENV GZ_VERSION=harmonic \
    GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ardupilot_gazebo/build \
    GZ_PARTITION=evader \
    ROVER_DESCRIPTION_MODELS=/opt/evader/share/evader_description/models \
    GZ_SIM_RESOURCE_PATH=/opt/evadersim/assets/models:/opt/evader/share/evader_description/models:/opt/evadersim/assets/worlds:/opt/ardupilot_gazebo/models:/opt/ardupilot_gazebo/worlds \
    PYTHONUNBUFFERED=1
