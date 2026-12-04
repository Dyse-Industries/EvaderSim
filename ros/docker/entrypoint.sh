#!/bin/bash
# Source ROS and the installed workspace. A mounted /opt/evader-py is reinstalled
# editable so a source edit is what the node imports. Metadata stays in the venv.
set -e
if [ -f /opt/evader-py/pyproject.toml ]; then
    PIP_ROOT_USER_ACTION=ignore python -m pip install -q --no-build-isolation --no-deps -e /opt/evader-py
fi
source /opt/ros/jazzy/setup.bash
source /opt/evadersim/setup.bash
if [ -f /ws/install/setup.bash ]; then
    source /ws/install/setup.bash
fi
exec "$@"
