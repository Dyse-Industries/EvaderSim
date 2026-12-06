#!/bin/bash
# Gazebo is ready when the iris JSON port is bound and the world pose topic exists.
# 9012 (rover) appears only after rover-spawn; that service waits on it separately.
# Cheap /proc check first so failed probes skip gz topic -l discovery.
set -euo pipefail
world=${WORLD_NAME:-air_ground}
# /proc/net/udp local port is hex (9002 -> 232A). mawk has no strtonum.
if ! awk -v p=232A 'NR>1 {
  split($2, a, ":");
  if (toupper(a[2]) == p) found=1
} END { exit found ? 0 : 1 }' /proc/net/udp; then
  exit 1
fi
if ! gz topic -l 2>/dev/null | grep -qx "/world/${world}/pose/info"; then
  exit 1
fi
