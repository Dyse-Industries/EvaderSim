# Editor image for completions and doc pop-ups. Not a compose service.
# Base: evader:ros (ROS 2 Jazzy, the workspace install, the Python packages).
#
# This image clears the companion entrypoint. Shells get the ROS environment
# from ~/.bashrc, which sources /opt/evader/setup.bash.
# sourced before exec. Copy the sourced ROS environment into ENV below. Do not
# include /ws/build Python paths: editable packages come from /workspace.
#
# Keep the companion image user (evadersim bakes host uid/gid). Do not retarget
# USER from localEnv:USER: that variable is unset inside the container, so a
# rebuild-from-container would pass an empty remoteUser and fail to attach.

FROM evader:ros

# Stay on the companion USER. Root uses apt directly; the host user has sudo.
RUN SUDO="$(test "$(id -u)" -eq 0 || command -v sudo 2>/dev/null || true)" \
 && $SUDO apt-get update \
 && $SUDO apt-get install -y --no-install-recommends git vim curl \
 && $SUDO git config --system --add safe.directory /workspace \
 && $SUDO rm -rf /var/lib/apt/lists/*

# The companion image already provides the Gazebo Python bindings.
RUN python3 -m pip install --user --no-cache-dir pymavlink 'ruff==0.17.6' \
 && SUDO="$(test "$(id -u)" -eq 0 || command -v sudo 2>/dev/null || true)" \
 && $SUDO ln -sf "$(python3 -m site --user-base)/bin/ruff" /usr/local/bin/ruff

COPY ros.pth /usr/local/lib/python3.12/dist-packages/

ENTRYPOINT []
CMD ["bash"]
