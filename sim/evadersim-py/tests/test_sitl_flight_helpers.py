"""Unit tests for FCU ready / sticky-arm helpers (no ROS)."""

from __future__ import annotations

import time
import unittest
from types import SimpleNamespace

from evadersim_py.sitl_flight_helpers import fcu_ready, wait_armed_sticky


class FcuReady(unittest.TestCase):
    """fcu_ready rejects boot/calibration and accepts a named mode."""

    def test_rejects_missing_and_calibrating(self) -> None:
        """None, CALIBRATING, INITIALISING, and empty mode are not ready."""
        self.assertFalse(fcu_ready(None))
        self.assertFalse(fcu_ready(SimpleNamespace(connected=True, system_status=2, mode="MANUAL")))
        self.assertFalse(
            fcu_ready(SimpleNamespace(connected=True, system_status=3, mode="INITIALISING"))
        )
        self.assertFalse(fcu_ready(SimpleNamespace(connected=True, system_status=3, mode="")))

    def test_accepts_standby_or_active_with_mode(self) -> None:
        """STANDBY/ACTIVE with a real mode is ready."""
        self.assertTrue(fcu_ready(SimpleNamespace(connected=True, system_status=3, mode="MANUAL")))
        self.assertTrue(fcu_ready(SimpleNamespace(connected=True, system_status=4, mode="GUIDED")))


class WaitArmedSticky(unittest.TestCase):
    """wait_armed_sticky requires a sustained armed window."""

    def test_never_armed(self) -> None:
        """Always-disarmed never passes."""
        self.assertFalse(wait_armed_sticky(lambda: False, 0.2, settle_s=0.1))

    def test_stays_armed(self) -> None:
        """Constant armed across settle_s passes."""
        self.assertTrue(wait_armed_sticky(lambda: True, 1.0, settle_s=0.15))

    def test_drops_before_settle(self) -> None:
        """A brief armed blip shorter than settle_s fails."""
        t0 = time.time()

        def flaky() -> bool:
            return (time.time() - t0) < 0.05

        self.assertFalse(wait_armed_sticky(flaky, 0.4, settle_s=0.2))


if __name__ == "__main__":
    unittest.main()
