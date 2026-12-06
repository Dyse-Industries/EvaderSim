#!/bin/bash
# Gazebo is ready when the world pose topic exists and the iris JSON port is bound.
# 9012 (rover) appears only after car-spawn; that service waits on it separately.
set -euo pipefail
world=${WORLD_NAME:-air_ground}
if ! gz topic -l 2>/dev/null | grep -qx "/world/${world}/pose/info"; then
  exit 1
fi
# /proc/net/udp local port is hex (9002 -> 232A). mawk has no strtonum.
if ! awk -v p=232A 'NR>1 {
  split($2, a, ":");
  if (toupper(a[2]) == p) found=1
} END { exit found ? 0 : 1 }' /proc/net/udp; then
  exit 1
fi
