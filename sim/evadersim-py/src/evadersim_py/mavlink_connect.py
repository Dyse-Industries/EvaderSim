"""MAVLink session helpers for simulation scenarios."""

from pymavlink import mavutil


def connect(url: str, source_system: int = 255, timeout: float = 120) -> mavutil.mavfile:
    """Open a MAVLink connection and wait for a heartbeat."""
    m = mavutil.mavlink_connection(url, source_system=source_system)
    m.wait_heartbeat(timeout=timeout)
    return m
