"""A stopwatch that does not count time the computer spent asleep.

When the Mac sleeps, Docker's virtual machine is suspended with everything in it, the
simulation included. On wake the wall clock jumps forward. Harness timeouts measured with
this stopwatch skip that jump, so a run that was asleep resumes where it stopped instead of
timing out. Any gap between two readings longer than MAX_GAP_S is treated as sleep: no
wait step blocks that long between readings.
"""

import logging
import time

log = logging.getLogger(__name__)

MAX_GAP_S = 30.0


class AwakeClock:
    """One stopwatch per wait step; asleep time is totalled across all of them."""

    total_paused_s = 0.0

    def __init__(self) -> None:
        """Start the stopwatch at the current wall time."""
        self._last = time.time()
        self._elapsed = 0.0

    def elapsed(self) -> float:
        """Elapsed seconds, with any gap longer than MAX_GAP_S counted as sleep."""
        now = time.time()
        gap = now - self._last
        self._last = now
        if gap > MAX_GAP_S:
            AwakeClock.total_paused_s += gap
            log.info(f"run: computer was asleep for {gap:.0f} s; the run resumes")
        else:
            self._elapsed += gap
        return self._elapsed
