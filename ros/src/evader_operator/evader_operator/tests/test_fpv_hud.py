"""Track word built from the operator bridge status snapshot."""

import unittest

from evader_operator.fpv_hud import hud_from_status


class Hud(unittest.TestCase):
    """The FPV image gets the active track state and nothing else."""

    def test_blank_without_status(self) -> None:
        """No snapshot draws no word."""
        self.assertEqual(hud_from_status(None), "")

    def test_active_state_only(self) -> None:
        """Pause, vehicles, and health stay off the image."""
        status = {
            "paused": True,
            "track": "LOCKED",
            "goal": "FOLLOW",
            "phase": "follow",
            "mission": "active",
            "health": {"level": "error", "checks": [{"name": "/ugv_estimator", "level": "error"}]},
            "vehicles": {
                "quad": {"armed": True, "mode": "Loiter", "voltage_v": 12.4},
                "car": {"armed": False, "mode": "Manual", "voltage_v": 11.9},
            },
        }
        self.assertEqual(hud_from_status(status), "LOCKED")

    def test_blank_when_track_missing(self) -> None:
        """A snapshot with no track word draws nothing."""
        self.assertEqual(hud_from_status({}), "")
        self.assertEqual(hud_from_status({"track": None}), "")
        self.assertEqual(hud_from_status({"track": "  "}), "")


if __name__ == "__main__":
    unittest.main()
