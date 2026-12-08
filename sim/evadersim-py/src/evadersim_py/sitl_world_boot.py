"""Boot the world, spawn the rover, and hold SITL serial 0."""

from __future__ import annotations

import logging
import threading
import time
from typing import Any

from evadersim_py.gz_port_ready import gz_world_up, tcp_up, udp_port_bound
from evadersim_py.gz_rover_spawn import spawn_rover, wait_for

log = logging.getLogger(__name__)


class Ports:
    """Hold both SITL serial-0 links open so the vehicles boot into the companion."""

    def __init__(self, copter: Any, rover: Any) -> None:
        """Start heartbeats on both serial-0 links."""
        self.copter, self.rover = copter, rover
        self.running = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while self.running:
            try:
                self.copter.mav.heartbeat_send(6, 8, 0, 0, 0)
                self.rover.mav.heartbeat_send(6, 8, 0, 0, 0)
                while self.copter.recv_match(blocking=False):
                    pass
                while self.rover.recv_match(blocking=False):
                    pass
            except OSError:
                if not self.running:
                    return
                raise
            time.sleep(1.0)

    def close(self) -> None:
        """Stop heartbeats, join the pump thread, then close both links."""
        self.running = False
        self._thread.join(timeout=2.0)
        self.copter.close()
        self.rover.close()


def boot(world: str, pose: dict[str, float]) -> Ports | None:
    """Wait for the world, ensure the rover (and 9012) exist, and hold serial 0."""
    from evadersim_py import mavlink_connect

    if not wait_for(lambda: gz_world_up(world), 300):
        log.error("Gazebo world did not come up")
        return None
    # rover-spawn usually creates the model; spawn here only if 9012 is still missing.
    if udp_port_bound(9012):
        log.info("rover ArduPilotPlugin already on 9012")
    else:
        reply = spawn_rover(pose, world)
        log.info(f"spawn reply {reply or '<none>'}")
    if not wait_for(lambda: udp_port_bound(9012), 120):
        log.error("rover ArduPilotPlugin port 9012 not bound")
        return None
    if not wait_for(lambda: tcp_up("127.0.0.1", 5770), 120):
        return None
    if not wait_for(lambda: tcp_up("127.0.0.1", 5760), 120):
        return None
    rover = mavlink_connect.connect("tcp:127.0.0.1:5770")
    copter = mavlink_connect.connect("tcp:127.0.0.1:5760")
    log.info("serial 0 open on both vehicles")
    return Ports(copter, rover)
