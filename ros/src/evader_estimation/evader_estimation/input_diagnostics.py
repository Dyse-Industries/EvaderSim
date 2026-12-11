"""Diagnostic status publishing and a per-input arrival rate.

The estimator chooses the level, the message, and the values. RateTracker
counts arrivals at the node clock.
"""

from __future__ import annotations

from collections import deque

from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.publisher import Publisher


def write_diagnostic(
    pub: Publisher,
    stamp: Time,
    name: str,
    level: int,
    message: str,
    **values: object,
) -> None:
    """Publish one status named ``ugv_estimator: <name>``."""
    status = DiagnosticStatus(
        level=level,
        name=f"ugv_estimator: {name}",
        message=message,
        hardware_id="ugv",
        values=[KeyValue(key=key, value=str(value)) for key, value in values.items()],
    )
    array = DiagnosticArray(status=[status])
    array.header.stamp = stamp
    pub.publish(array)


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
