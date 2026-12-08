#!/bin/bash
# Create the quad once Gazebo is healthy so its ArduPilotPlugin binds UDP 9002.
# Compose already gates this service on gz: service_healthy.
set -euo pipefail
python3 - <<PY
from evadersim_py.gz_rover_spawn import spawn_quad
import os
pose = {
    "n": float(os.environ.get("QUAD_NORTH", "0")),
    "e": float(os.environ.get("QUAD_EAST", "0")),
    "yaw_deg": float(os.environ.get("QUAD_HEADING", "0")),
}
model = os.environ.get("QUAD_MODEL", "evadersim_quad")
print(spawn_quad(pose, os.environ.get("WORLD_NAME", "air_ground"), model=model))
PY
python3 -m evadersim_py.gz_port_ready udp --port 9002 --timeout 60
