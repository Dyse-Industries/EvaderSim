#!/bin/bash
# Source ROS and the installed workspace, then run the container command.
set -e
source /opt/ros/jazzy/setup.bash
source /opt/evader/setup.bash
if [ -f /ws/install/setup.bash ]; then
    source /ws/install/setup.bash
fi
exec "$@"
