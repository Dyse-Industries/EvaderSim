"""HUD text built from rc-bridge status snapshots."""

import unittest
from datetime import UTC, datetime

from evader_operator.fpv import hud_from_status, hud_stamp


class Hud(unittest.TestCase):
    """Status snapshots become FPV overlay lines and battery bars."""

    def test_stamp(self) -> None:
        """Stamp is UTC datetime plus machine id."""
        now = datetime(2026, 4, 4, 15, 17, 30, tzinfo=UTC)
        self.assertEqual(
            hud_stamp(now=now, machine_id="sim-host"), "2026-04-04 15:17:30Z  sim-host"
        )

    def test_waiting_without_status(self) -> None:
        """No bridge status yields a waiting line and no batteries."""
        now = datetime(2026, 4, 4, 15, 17, 30, tzinfo=UTC)
        lines, batteries = hud_from_status(None, now=now, machine_id="sim-host")
        self.assertEqual(lines, ["2026-04-04 15:17:30Z  sim-host", "status: waiting for bridge"])
        self.assertEqual(batteries, [])

    def test_vehicle_state_and_pause(self) -> None:
        """Armed mode, voltage, battery, and pause become HUD fields."""
        now = datetime(2026, 4, 4, 15, 17, 30, tzinfo=UTC)
        status = {
            "paused": True,
            "vehicles": {
                "quad": {
                    "armed": True,
                    "mode": "Loiter",
                    "voltage_v": 12.4,
                    "battery_pct": 87,
                    "error": None,
                },
                "car": {
                    "armed": False,
                    "mode": "Manual",
                    "voltage_v": 11.9,
                    "battery_pct": 40,
                    "error": None,
                },
            },
        }
        lines, batteries = hud_from_status(status, now=now, machine_id="sim-host")
        self.assertEqual(lines[0], "2026-04-04 15:17:30Z  sim-host")
        self.assertEqual(lines[1], "PAUSED")
        self.assertIn("quad: Armed Loiter 12.4V", lines)
        self.assertIn("car: Disarmed Manual 11.9V", lines)
        self.assertEqual(batteries, [("quad", 87.0), ("car", 40.0)])


if __name__ == "__main__":
    unittest.main()
