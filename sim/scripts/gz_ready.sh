#!/bin/bash
# Gazebo is ready when the world pose topic exists. The vehicles' JSON ports (9002 quad,
# 9012 rover) appear only after quad-spawn and rover-spawn; those services wait on them.
set -euo pipefail
world=${WORLD_NAME:-air_ground}
if ! gz topic -l 2>/dev/null | grep -qx "/world/${world}/pose/info"; then
  exit 1
fi
