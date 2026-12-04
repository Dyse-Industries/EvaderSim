#!/bin/bash
# Source ROS, the installed workspace, and a dev build in /ws/install when present.
# /opt/evader-py is the image copy, or a SITL bind mount of the project tree.
# An editable install makes a source edit what the node imports. --no-deps keeps
# the apt numpy. Metadata written into the tree is given back to its owner.
set -e
if [ -f /opt/evader-py/pyproject.toml ]; then
    owner=$(stat -c '%u:%g' /opt/evader-py)
    PIP_ROOT_USER_ACTION=ignore python3 -m pip install -q -e /opt/evader-py --no-deps --no-build-isolation
    chown -R "$owner" /opt/evader-py/*.egg-info /opt/evader-py/*.dist-info 2>/dev/null || true
fi
source /opt/ros/jazzy/setup.bash
source /opt/evadersim/setup.bash
if [ -f /ws/install/setup.bash ]; then
    source /ws/install/setup.bash
fi
exec "$@"
