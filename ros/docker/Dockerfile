# Companion image: ROS 2 Jazzy, mavros, mavlink-router and the EvaderSim workspace.
# The same image runs in the simulation and on the Raspberry Pi 5
# (linux/amd64 and linux/arm64). Build context: ros/.

# Multi-arch index digest of ros:jazzy-ros-base.
ARG ROS_BASE=ros:jazzy-ros-base@sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6


FROM ${ROS_BASE} AS mavlink-router
ARG DEBIAN_FRONTEND=noninteractive
# Tag v4.
ARG MAVLINK_ROUTER_REF=42529d55b665e0a9a29e424e186f514c56c2e5b5

RUN apt-get update && apt-get install -y --no-install-recommends \
        git meson ninja-build pkg-config g++ ca-certificates \
    && rm -rf /var/lib/apt/lists/*

RUN git init /src && cd /src \
    && git remote add origin https://github.com/mavlink-router/mavlink-router.git \
    && git fetch --depth 1 origin ${MAVLINK_ROUTER_REF} \
    && git checkout FETCH_HEAD \
    && git submodule update --init --recursive --depth 1 \
    && meson setup build . --buildtype=release -Dsystemdsystemunitdir=/usr/lib/systemd/system \
    && ninja -C build src/mavlink-routerd \
    && install -m 0755 build/src/mavlink-routerd /usr/local/bin/mavlink-routerd


FROM ${ROS_BASE} AS companion
ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-mavros ros-jazzy-mavros-msgs geographiclib-tools \
        ros-jazzy-rosbag2-storage-mcap ros-jazzy-foxglove-bridge \
        ros-jazzy-vision-msgs ros-jazzy-cv-bridge ros-jazzy-tf2-ros-py \
        python3-opencv python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# Geoid used by mavros for AMSL/ellipsoid conversion; mavros exits at startup without it.
RUN geographiclib-get-geoids egm96-5

COPY --from=mavlink-router /usr/local/bin/mavlink-routerd /usr/local/bin/mavlink-routerd

ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp

COPY src /ws/src
RUN . /opt/ros/jazzy/setup.sh \
    && cd /ws \
    && colcon build --merge-install --install-base /opt/evadersim \
        --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf /ws/build /ws/log

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
WORKDIR /ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
