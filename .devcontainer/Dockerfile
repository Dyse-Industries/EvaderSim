# Editor image for completions and doc pop-ups. Not a compose service.
# Base: evadersim-companion:dev (ROS 2 Jazzy, the workspace install, evader-py).
#
# The companion entrypoint sources the ROS setup files and reinstalls evader-py.
# This image clears that entrypoint. Cursor starts its language server with
# docker exec, which inherits ENV from the image, not variables a shell sourced
# before exec. The values below are that entrypoint's environment
# (`docker run --rm evadersim-companion:dev printenv`). PYTHONPATH is not set
# here: the dev container prepends the mounted source tree, which this image
# does not have.
#
# LD_LIBRARY_PATH names aarch64-linux-gnu because that is what this companion
# image printed. Recapture printenv when the companion environment changes.

FROM evadersim-companion:dev

USER root

ARG USERNAME=root

RUN apt-get update \
 && apt-get install -y --no-install-recommends git \
 && rm -rf /var/lib/apt/lists/* \
 && if [ -n "$USERNAME" ] && [ "$USERNAME" != "root" ] && ! id -u "$USERNAME" >/dev/null 2>&1; then \
      useradd --create-home --shell /bin/bash --badname "$USERNAME"; \
    fi

ENV AMENT_PREFIX_PATH=/opt/evadersim:/opt/ros/jazzy \
    CMAKE_PREFIX_PATH=/opt/evadersim \
    COLCON_PREFIX_PATH=/opt/evadersim \
    LD_LIBRARY_PATH=/opt/evadersim/lib:/opt/ros/jazzy/lib/aarch64-linux-gnu:/opt/ros/jazzy/lib \
    PATH=/opt/ros/jazzy/bin:/opt/.venv/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
    ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \
    ROS_DISTRO=jazzy \
    ROS_PYTHON_VERSION=3 \
    ROS_VERSION=2

ENTRYPOINT []
CMD ["bash"]

USER ${USERNAME}
