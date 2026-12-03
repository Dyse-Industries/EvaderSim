#!/bin/bash
# Source ROS, the installed workspace, and a dev build in /ws/install when present.
set -e
source /opt/ros/jazzy/setup.bash
source /opt/evadersim/setup.bash
if [ -f /ws/install/setup.bash ]; then
    source /ws/install/setup.bash
fi
exec "$@"
