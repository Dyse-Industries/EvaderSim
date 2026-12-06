"""HUD text built from rc-bridge status snapshots."""

import unittest
from datetime import UTC, datetime

from evader_operator.fpv_hud import (
    activity_label,
    health_badge,
    hud_from_status,
    hud_stamp,
    phase_mark,
)


class Hud(unittest.TestCase):
    """Status snapshots become FPV overlay lines and a health badge."""

    def test_stamp(self) -> None:
        """Stamp is UTC datetime plus machine id."""
        now = datetime(2026, 4, 4, 15, 17, 30, tzinfo=UTC)
        self.assertEqual(
            hud_stamp(now=now, machine_id="sim-host"), "2026-04-04 15:17:30Z  sim-host"
        )

    def test_waiting_without_status(self) -> None:
        """No bridge status yields a waiting line and unknown health."""
        now = datetime(2026, 4, 4, 15, 17, 30, tzinfo=UTC)
        lines, health = hud_from_status(None, now=now, machine_id="sim-host")
        self.assertEqual(lines, ["2026-04-04 15:17:30Z  sim-host", "status: waiting for bridge"])
        self.assertEqual(health, ("warn", "health ?"))

    def test_activity_and_phase_marks(self) -> None:
        """Goal/mission collapse to one word; flight phase is a distinct mark."""
        self.assertEqual(activity_label("FOLLOW", "active"), "Following")
        self.assertEqual(activity_label("CONNECT", "active"), "Connecting")
        self.assertEqual(activity_label(None, "idle"), "Idle")
        self.assertEqual(phase_mark("follow"), "*")
        self.assertEqual(phase_mark("idle"), "-")
        self.assertEqual(phase_mark("goto"), ">")
        self.assertEqual(phase_mark("hold"), "=")

    def test_vehicle_state_and_health(self) -> None:
        """Armed mode, voltage, pause, compact stack line, and health become HUD fields."""
        now = datetime(2026, 4, 4, 15, 17, 30, tzinfo=UTC)
        status = {
            "paused": True,
            "track": "LOCKED",
            "goal": "FOLLOW",
            "phase": "follow",
            "mission": "active",
            "health": {
                "level": "error",
                "checks": [
                    {
                        "name": "/ugv/ugv_estimator",
                        "level": "error",
                        "message": "not running",
                    }
                ],
            },
            "vehicles": {
                "quad": {
                    "armed": True,
                    "mode": "Loiter",
                    "voltage_v": 12.4,
                    "error": None,
                },
                "car": {
                    "armed": False,
                    "mode": "Manual",
                    "voltage_v": 11.9,
                    "error": None,
                },
            },
        }
        lines, health = hud_from_status(status, now=now, machine_id="sim-host")
        self.assertEqual(lines[0], "2026-04-04 15:17:30Z  sim-host")
        self.assertEqual(lines[1], "PAUSED")
        self.assertIn("LOCKED  Following  *", lines)
        self.assertIn("quad: Armed Loiter 12.4V", lines)
        self.assertIn("car: Disarmed Manual 11.9V", lines)
        self.assertEqual(health, ("error", "ugv_estimator not running"))

    def test_health_badge_ok(self) -> None:
        """Healthy snapshot draws a short ok label."""
        self.assertEqual(health_badge({"level": "ok", "checks": []}), ("ok", "health ok"))


if __name__ == "__main__":
    unittest.main()
