#!/bin/bash
# Create the rover model once Gazebo is healthy so ArduPilotPlugin binds UDP 9012.
# Compose already gates this service on gz: service_healthy.
set -euo pipefail
python3 - <<PY
from evadersim_py.gz_rover_spawn import spawn_rover
import os
pose = {
    "n": float(os.environ.get("ROVER_NORTH", "3")),
    "e": float(os.environ.get("ROVER_EAST", "0")),
    "yaw_deg": float(os.environ.get("ROVER_HEADING", "0")),
}
model = os.environ.get("ROVER_MODEL", "evadersim_rover")
print(spawn_rover(pose, os.environ.get("WORLD_NAME", "air_ground"), model=model))
PY
python3 -m evadersim_py.gz_port_ready udp --port 9012 --timeout 60
