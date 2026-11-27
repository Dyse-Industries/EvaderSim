# Simulation images.
#   sitl:   ArduPilot SITL (Rover + Copter) built from a pinned commit.
#   gazebo: sitl + Gazebo Harmonic + ardupilot_gazebo plugin (pinned commit).

FROM ubuntu:24.04 AS sitl

ARG DEBIAN_FRONTEND=noninteractive
# Pinned to the commit of the local ~/ardupilot checkout (Rover 4.5.7 / Plane-4.5 branch).
ARG ARDUPILOT_REPO=https://github.com/ArduPilot/ardupilot.git
ARG ARDUPILOT_REF=5ddc3da537c569fbffc91fb2e70260e1ee7f61cd

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential g++ git ccache rsync python3 python3-venv python3-dev \
        libxml2-dev libxslt1-dev ca-certificates \
    && rm -rf /var/lib/apt/lists/*

RUN python3 -m venv --system-site-packages /opt/venv
ENV PATH=/opt/venv/bin:$PATH
RUN pip install --no-cache-dir empy==3.3.4 future pexpect pymavlink dronecan lxml numpy

RUN git config --global --add safe.directory '*' \
    && git init /ardupilot && cd /ardupilot \
    && git remote add origin ${ARDUPILOT_REPO} \
    && git fetch --depth 1 origin ${ARDUPILOT_REF} \
    && git checkout FETCH_HEAD \
    && git submodule update --init --recursive --depth 1

WORKDIR /ardupilot
RUN ./waf configure --board sitl && ./waf rover copter \
    && rm -rf build/sitl/ArduCopter build/sitl/Rover build/sitl/libraries/*.o
ENV PATH=/ardupilot/Tools/autotest:$PATH


FROM sitl AS gazebo

ARG DEBIAN_FRONTEND=noninteractive
ARG ARDUPILOT_GAZEBO_REF=f116b03552d05c8d0b0bed5ed67033a1183121d1

RUN apt-get update && apt-get install -y --no-install-recommends curl gnupg lsb-release \
    && curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
        > /etc/apt/sources.list.d/gazebo-stable.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        gz-harmonic libgz-sim8-dev python3-gz-transport13 python3-gz-msgs10 \
        cmake rapidjson-dev libopencv-dev \
        libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
        gstreamer1.0-plugins-bad gstreamer1.0-libav gstreamer1.0-gl \
        mesa-utils libegl1 libgl1-mesa-dri xvfb \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y --no-install-recommends cppzmq-dev libzmq3-dev \
    && rm -rf /var/lib/apt/lists/*

RUN pip install --no-cache-dir opencv-python-headless

RUN git init /opt/ardupilot_gazebo && cd /opt/ardupilot_gazebo \
    && git remote add origin https://github.com/ArduPilot/ardupilot_gazebo.git \
    && git fetch --depth 1 origin ${ARDUPILOT_GAZEBO_REF} \
    && git checkout FETCH_HEAD \
    && cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo \
    && cmake --build build -j"$(nproc)"

ENV GZ_VERSION=harmonic \
    GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ardupilot_gazebo/build \
    GZ_SIM_RESOURCE_PATH=/opt/ardupilot_gazebo/models:/opt/ardupilot_gazebo/worlds:/sim/models:/sim/worlds


FROM gazebo AS viz
# Browser-viewable desktop (Xvfb + x11vnc + noVNC) for the Gazebo GUI.
ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        x11vnc novnc websockify fluxbox procps \
    && rm -rf /var/lib/apt/lists/*
ENV DISPLAY=:1 LIBGL_ALWAYS_SOFTWARE=1
COPY viz-desktop.sh /usr/local/bin/viz-desktop
RUN chmod +x /usr/local/bin/viz-desktop
EXPOSE 6080
