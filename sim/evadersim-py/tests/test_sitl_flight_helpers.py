"""Unit tests for FCU ready / sticky-arm helpers (no ROS)."""

from __future__ import annotations

import logging
import time
import unittest
from types import SimpleNamespace

from evadersim_py.sitl_flight_helpers import (
    TRACK_ACQUIRING,
    TRACK_LOCKED,
    TRACK_LOST,
    TelemetryLogger,
    fcu_ready,
    wait_armed_sticky,
)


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


class TelemetryLoggerTests(unittest.TestCase):
    """TelemetryLogger logs state transitions without duplicate spam."""

    def test_logs_transitions_and_formats_status(self) -> None:
        """Verify state transitions log once and format status cleanly."""
        logger = logging.getLogger("test.telemetry")
        tel = TelemetryLogger(logger)
        with self.assertLogs(logger, level="INFO") as cm:
            tel.on_uav_state(False, "STABILIZE")
            tel.on_uav_state(False, "STABILIZE")
            tel.on_uav_state(True, "GUIDED")
            tel.on_extended_state(0)
            tel.on_extended_state(1)
            tel.on_extended_state(3)
            tel.on_extended_state(2)
            tel.on_track_status(TRACK_ACQUIRING, float("nan"), 0)
            tel.on_track_status(TRACK_LOCKED, 19.8, 0)
            tel.on_track_status(TRACK_LOCKED, 19.9, 0)
            tel.on_rover_arm(1)
            tel.on_rover_arm(2)
            tel.on_track_status(TRACK_LOST, 19.5, 1)

        self.assertEqual(
            cm.output,
            [
                "INFO:test.telemetry:uav: DISARMED/STABILIZE",
                "INFO:test.telemetry:uav: DISARMED/STABILIZE -> ARMED/GUIDED",
                "INFO:test.telemetry:uav landed: ON_GROUND",
                "INFO:test.telemetry:uav landed: ON_GROUND -> TAKEOFF",
                "INFO:test.telemetry:uav landed: TAKEOFF -> IN_AIR",
                "INFO:test.telemetry:track: ACQUIRING",
                "INFO:test.telemetry:track: ACQUIRING -> LOCKED (h=19.8m)",
                "INFO:test.telemetry:rover_arm: DISARM",
                "INFO:test.telemetry:rover_arm: DISARM -> ARM",
                "INFO:test.telemetry:track: LOCKED -> LOST (h=19.5m, losses=1)",
            ],
        )
        self.assertEqual(
            tel.status_line("drive"),
            "status: step=drive uav=ARMED/GUIDED landed=IN_AIR h=19.5m track=LOST rover_arm=ARM",
        )


if __name__ == "__main__":
    unittest.main()
