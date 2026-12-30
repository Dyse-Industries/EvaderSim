# Editor image for completions and doc pop-ups. Not a compose service.
# Base: evader:ros (ROS 2 Jazzy, the workspace install, the Python packages).
#
# This image clears the companion entrypoint. Shells get the ROS environment
# from ~/.bashrc, which sources /opt/evader/setup.bash. The repo is mounted at /ws.
#
# Keep the companion image user (evadersim bakes host uid/gid). Do not retarget
# USER from localEnv:USER: that variable is unset inside the container, so a
# rebuild-from-container would pass an empty remoteUser and fail to attach.

FROM evader:ros

ENV AMENT_PREFIX_PATH=/opt/evader:/opt/ros/${ROS_DISTRO} \
    LD_LIBRARY_PATH=/opt/evader/lib:/opt/ros/${ROS_DISTRO}/lib

# Stay on the companion USER. Root uses apt directly; the host user has sudo.
RUN SUDO="$(test "$(id -u)" -eq 0 || command -v sudo 2>/dev/null || true)" \
 && $SUDO apt-get update \
 && $SUDO apt-get install -y --no-install-recommends git vim curl \
 && $SUDO git config --system --add safe.directory /ws \
 && $SUDO rm -rf /var/lib/apt/lists/*

# The companion image already provides the Gazebo Python bindings.
RUN python3 -m pip install --user --no-cache-dir pymavlink 'ruff==0.17.6' \
 && SUDO="$(test "$(id -u)" -eq 0 || command -v sudo 2>/dev/null || true)" \
 && $SUDO ln -sf "$(python3 -m site --user-base)/bin/ruff" /usr/local/bin/ruff

RUN PY=$(python3 -c 'import sys; print("python%d.%d" % sys.version_info[:2])') \
 && ROS="/opt/ros/$ROS_DISTRO" \
 && SUDO="$(test "$(id -u)" -eq 0 || command -v sudo 2>/dev/null || true)" \
 && printf '%s\n' \
      "/opt/evader/lib/$PY/site-packages" \
      "$ROS/lib/$PY/site-packages" \
      "$ROS/opt/gz_transport_vendor/lib/python" \
      "$ROS/opt/gz_msgs_vendor/lib/python" \
    | $SUDO tee "/usr/local/lib/$PY/dist-packages/ros.pth" > /dev/null

RUN echo 'source /opt/evader/setup.bash' >> ~/.bashrc

ENTRYPOINT []
CMD ["bash"]
