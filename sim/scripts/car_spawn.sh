#!/bin/bash
# Create the car model once Gazebo is up so ArduPilotPlugin binds UDP 9012.
set -euo pipefail
world=${WORLD_NAME:-air_ground}
python3 -m evadersim_py.wait gz --world "$world"
python3 - <<PY
from evadersim_py.world import spawn_car
import os
pose = {
    "n": float(os.environ.get("CAR_NORTH", "3")),
    "e": float(os.environ.get("CAR_EAST", "0")),
    "yaw_deg": float(os.environ.get("CAR_HEADING", "0")),
}
print(spawn_car(pose, os.environ.get("WORLD_NAME", "air_ground")))
PY
python3 -m evadersim_py.wait udp --port 9012 --timeout 60
