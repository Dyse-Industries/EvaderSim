"""Boot the world, spawn the car, and hold SITL serial 0."""

from __future__ import annotations

import logging
import threading
import time
from typing import Any

from evader_sim_py.wait import gz_world_up, tcp_up
from evader_sim_py.world import spawn_car, wait_for

log = logging.getLogger(__name__)


class Ports:
    """Hold both SITL serial-0 links open so the vehicles boot into the companion."""

    def __init__(self, copter: Any, rover: Any) -> None:
        """Start heartbeats on both serial-0 links."""
        self.copter, self.rover = copter, rover
        self.running = True
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self) -> None:
        while self.running:
            self.copter.mav.heartbeat_send(6, 8, 0, 0, 0)
            self.rover.mav.heartbeat_send(6, 8, 0, 0, 0)
            while self.copter.recv_match(blocking=False):
                pass
            while self.rover.recv_match(blocking=False):
                pass
            time.sleep(1.0)

    def close(self) -> None:
        """Stop heartbeats and close both links."""
        self.running = False
        self.copter.close()
        self.rover.close()


def boot(world: str, pose: dict[str, float]) -> Ports | None:
    """Wait for the world, spawn the car, and hold serial 0."""
    from evader_sim_py import mav

    if not wait_for(lambda: gz_world_up(world), 300):
        log.error("run: Gazebo world did not come up")
        return None
    reply = spawn_car(pose, world)
    log.info(f"run: spawn reply {reply or '<none>'}")
    if not wait_for(lambda: tcp_up("127.0.0.1", 5770), 120):
        return None
    if not wait_for(lambda: tcp_up("127.0.0.1", 5760), 120):
        return None
    rover = mav.connect("tcp:127.0.0.1:5770")
    copter = mav.connect("tcp:127.0.0.1:5760")
    log.info("run: serial 0 open on both vehicles")
    return Ports(copter, rover)
