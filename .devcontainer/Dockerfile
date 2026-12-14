# Editor image for completions and doc pop-ups. Not a compose service.
# Base: evader:ros (ROS 2 Jazzy, the workspace install, the Python packages).
#
# This image clears the companion entrypoint. Cursor starts its language server
# with docker exec, which inherits ENV from the image, not variables a shell
# sourced before exec. Copy the sourced ROS environment into ENV below. Do not
# include /ws/build Python paths: editable packages come from /workspace.
#
# Keep the companion image user (evadersim bakes host uid/gid). Do not retarget
# USER from localEnv:USER: that variable is unset inside the container, so a
# rebuild-from-container would pass an empty remoteUser and fail to attach.

FROM evader:ros

# Stay on the companion USER. Root uses apt directly; the host user has sudo.
RUN if [ "$(id -u)" -eq 0 ]; then \
      apt-get update \
   && apt-get install -y --no-install-recommends git \
   && rm -rf /var/lib/apt/lists/*; \
    else \
      sudo apt-get update \
   && sudo apt-get install -y --no-install-recommends git \
   && sudo rm -rf /var/lib/apt/lists/*; \
    fi

# The companion image already provides the Gazebo Python bindings.
RUN python3 -m pip install --user --no-cache-dir pymavlink 'ruff==0.17.6' \
 && if [ "$(id -u)" -eq 0 ]; then \
      ln -sf "$(python3 -m site --user-base)/bin/ruff" /usr/local/bin/ruff; \
    else \
      sudo ln -sf "$(python3 -m site --user-base)/bin/ruff" /usr/local/bin/ruff; \
    fi

ENV AMENT_PREFIX_PATH=/opt/evader:/opt/ros/jazzy \
    CMAKE_PREFIX_PATH=/opt/evader:/opt/ros/jazzy/opt/gz_transport_vendor:/opt/ros/jazzy/opt/gz_msgs_vendor:/opt/ros/jazzy/opt/gz_math_vendor:/opt/ros/jazzy/opt/gz_utils_vendor:/opt/ros/jazzy/opt/gz_tools_vendor:/opt/ros/jazzy/opt/gz_cmake_vendor \
    COLCON_PREFIX_PATH=/opt/evader \
    GZ_CONFIG_PATH=/opt/ros/jazzy/opt/gz_transport_vendor/share/gz:/opt/ros/jazzy/opt/gz_msgs_vendor/share/gz \
    LD_LIBRARY_PATH=/opt/evader/lib:/opt/ros/jazzy/lib/aarch64-linux-gnu:/opt/ros/jazzy/lib/x86_64-linux-gnu:/opt/ros/jazzy/opt/gz_transport_vendor/lib:/opt/ros/jazzy/opt/gz_msgs_vendor/lib:/opt/ros/jazzy/opt/gz_math_vendor/lib:/opt/ros/jazzy/opt/gz_utils_vendor/lib:/opt/ros/jazzy/opt/gz_tools_vendor/lib:/opt/ros/jazzy/opt/gz_cmake_vendor/lib:/opt/ros/jazzy/lib \
    PATH=/opt/ros/jazzy/opt/gz_msgs_vendor/bin:/opt/ros/jazzy/opt/gz_tools_vendor/bin:/opt/ros/jazzy/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
    PYTHONPATH=/opt/evader/lib/python3.12/site-packages:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python:/opt/ros/jazzy/opt/gz_math_vendor/lib/python:/opt/ros/jazzy/lib/python3.12/site-packages \
    ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \
    ROS_DISTRO=jazzy \
    ROS_PYTHON_VERSION=3 \
    ROS_VERSION=2

ENTRYPOINT []
CMD ["bash"]
