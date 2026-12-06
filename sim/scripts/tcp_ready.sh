#!/bin/bash
# Exit 0 when a local TCP port is listening (IPv4). Usage: tcp_ready.sh 5760
set -euo pipefail
port=${1:?usage: tcp_ready.sh PORT}
hex=$(printf '%04X' "$port")
awk -v p="$hex" 'NR>1 {
  split($2, a, ":");
  if (toupper(a[2]) == p && $4 == "0A") found=1
} END { exit found ? 0 : 1 }' /proc/net/tcp
