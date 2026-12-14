#!/bin/bash
# Source ROS and the installed workspace, then run the container command.
set -e
source /opt/ros/jazzy/setup.bash
source /opt/evader/setup.bash
exec "$@"
