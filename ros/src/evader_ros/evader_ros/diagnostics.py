"""Node status on ``/diagnostics`` and a per-input arrival rate.

Statuses follow the MAVROS ``diagnostic_updater`` form: ``<fully qualified
node>: <task>`` with the vehicle's UAS hardware id. One publish carries every
status of the node. RateTracker counts arrivals at the node clock.
"""

from __future__ import annotations

from collections import deque

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node

# mavros_node sets the UAS url to /uas{tgt_system} and the diagnostic hardware
# id to uas:// plus that url. The quad is system 1, the rover is system 2
# (config/mavros/uav.yaml, ugv.yaml).
_UAS_HARDWARE_ID = {"uav": "uas:///uas1", "ugv": "uas:///uas2"}


def diagnostic_hardware_id(namespace: str, node_name: str = "") -> str:
    """MAVROS UAS hardware id for this vehicle. ``none`` when it is not one."""
    vehicle = namespace.strip("/").split("/")[0]
    if vehicle in _UAS_HARDWARE_ID:
        return _UAS_HARDWARE_ID[vehicle]
    for key, hwid in _UAS_HARDWARE_ID.items():
        if node_name == key or node_name.startswith(f"{key}_"):
            return hwid
    if node_name == "evader_estimator":
        return _UAS_HARDWARE_ID["ugv"]
    return "none"


def diagnostic_status_name(fqn: str, task: str) -> str:
    """``diagnostic_updater`` status name: ``<fully qualified node>: <task>``."""
    return f"{fqn}: {task}"


class DiagnosticsPublisher:
    """This node's statuses on ``/diagnostics``."""

    def __init__(self, node: Node) -> None:
        """Create the ``/diagnostics`` publisher."""
        self._node = node
        self._pub = node.create_publisher(DiagnosticArray, "/diagnostics", 10)

    def status(
        self, task: str, level: bytes | int, message: str, **values: object
    ) -> DiagnosticStatus:
        """One ``<fully qualified node>: <task>`` status with this vehicle's hardware id."""
        node = self._node
        return DiagnosticStatus(
            # These constants are one-byte values. int() rejects them.
            level=level if isinstance(level, (bytes, bytearray)) else bytes([int(level)]),
            name=diagnostic_status_name(node.get_fully_qualified_name(), task),
            message=message,
            hardware_id=diagnostic_hardware_id(node.get_namespace(), node.get_name()),
            values=[KeyValue(key=str(key), value=str(value)) for key, value in values.items()],
        )

    def publish(self, statuses: list[DiagnosticStatus]) -> None:
        """Publish this node's statuses in one array, stamped on the node clock."""
        array = DiagnosticArray(status=statuses)
        array.header.stamp = self._node.get_clock().now().to_msg()
        self._pub.publish(array)


class RateTracker:
    """Arrival times for one input. The estimator owns one per subscription."""

    def __init__(self, window_s: float = 2.0) -> None:
        """Keep arrivals inside ``window_s`` when computing the rate."""
        if window_s <= 0.0:
            raise ValueError("window_s must be positive")
        self._window_ns = round(window_s * 1e9)
        self._times: deque[int] = deque()
        self._last_ns: int | None = None

    def tick(self, t_ns: int) -> None:
        """Record one arrival at ``t_ns`` nanoseconds."""
        t_ns = self._rewind(t_ns)
        self._times.append(t_ns)
        self._last_ns = t_ns
        self._trim(t_ns)

    def rate_hz(self, now_ns: int) -> float:
        """Arrivals per second inside the window. Zero until the second arrival."""
        now_ns = self._rewind(now_ns)
        self._trim(now_ns)
        times = self._times
        if len(times) < 2:
            return 0.0
        span_s = (times[-1] - times[0]) / 1e9
        if span_s <= 0.0:
            return float("inf")
        return (len(times) - 1) / span_s

    def age_s(self, now_ns: int) -> float | None:
        """Seconds since the last arrival. None before the first."""
        now_ns = self._rewind(now_ns)
        if self._last_ns is None:
            return None
        return (now_ns - self._last_ns) / 1e9

    def _rewind(self, t_ns: int) -> int:
        t_ns = int(t_ns)
        if self._last_ns is not None and t_ns < self._last_ns:
            self._times.clear()
            self._last_ns = None
        return t_ns

    def _trim(self, now_ns: int) -> None:
        limit = self._window_ns
        while self._times and now_ns - self._times[0] > limit:
            self._times.popleft()
