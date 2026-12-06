#!/bin/bash
# Source ROS and the installed workspace. A mounted /opt/evader-py is already
# editable in the image, so .py edits import without a reinstall. Reinstall when
# pyproject.toml diverges from the image stamp, or when EVADER_REINSTALL=1.
set -e
stamp=/opt/evader/.evader-py-pyproject-fp
if [ -f /opt/evader-py/pyproject.toml ]; then
    cur=$(sha256sum /opt/evader-py/pyproject.toml | awk '{print $1}')
    if [ "${EVADER_REINSTALL:-0}" = "1" ] || [ "${EVADER_REINSTALL:-}" = "true" ] \
        || { [ -f "$stamp" ] && [ "$(cat "$stamp")" != "$cur" ]; }; then
        PIP_ROOT_USER_ACTION=ignore python -m pip install -q --no-build-isolation --no-deps -e /opt/evader-py
        echo "$cur" > "$stamp"
    fi
fi
source /opt/ros/jazzy/setup.bash
source /opt/evader/setup.bash
if [ -f /ws/install/setup.bash ]; then
    source /ws/install/setup.bash
fi
exec "$@"
