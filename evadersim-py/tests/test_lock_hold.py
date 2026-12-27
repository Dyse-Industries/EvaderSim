"""Unit tests for track lock-hold counting."""

from __future__ import annotations

import unittest

from evadersim_py.mission_client import LockHold

TRACK_LOCKED, TRACK_COASTING, TRACK_LOST = 1, 2, 3


class LockHoldTests(unittest.TestCase):
    """LockHold acquisition and LOST counting after first LOCKED."""

    def test_never_locked(self) -> None:
        """No LOCKED sample leaves lock not acquired."""
        lock = LockHold()
        lock.on_state(0)
        lock.on_state(TRACK_LOST)
        self.assertFalse(lock.acquired)
        self.assertEqual(lock.losses, 0)
        self.assertFalse(lock.ok)
        snap = lock.snapshot()
        self.assertFalse(snap["lock_acquired"])
        self.assertEqual(snap["lock_losses"], 0)
        self.assertIsNone(snap["locked_frac"])

    def test_hold_without_loss(self) -> None:
        """Continuous LOCKED reports ok with locked_frac 1."""
        lock = LockHold()
        for _ in range(5):
            lock.on_state(TRACK_LOCKED)
        self.assertTrue(lock.acquired)
        self.assertEqual(lock.losses, 0)
        self.assertTrue(lock.ok)
        self.assertEqual(lock.snapshot()["locked_frac"], 1.0)

    def test_counts_locked_to_lost(self) -> None:
        """Each entry into LOST after first lock increments losses."""
        lock = LockHold()
        lock.on_state(TRACK_LOCKED)
        lock.on_state(TRACK_LOCKED)
        lock.on_state(TRACK_LOST)
        lock.on_state(TRACK_LOCKED)
        lock.on_state(TRACK_LOST)
        self.assertTrue(lock.acquired)
        self.assertEqual(lock.losses, 2)
        self.assertFalse(lock.ok)

    def test_coasting_then_lost_counts(self) -> None:
        """COASTING is not a loss; COASTING→LOST is."""
        lock = LockHold()
        lock.on_state(TRACK_LOCKED)
        lock.on_state(TRACK_COASTING)
        lock.on_state(TRACK_COASTING)
        self.assertEqual(lock.losses, 0)
        self.assertTrue(lock.ok)
        lock.on_state(TRACK_LOST)
        self.assertEqual(lock.losses, 1)
        self.assertFalse(lock.ok)

    def test_acquiring_to_lost_before_lock_ignored(self) -> None:
        """LOST before the first LOCKED does not count as a loss."""
        lock = LockHold()
        lock.on_state(0)
        lock.on_state(TRACK_LOST)
        lock.on_state(TRACK_LOCKED)
        self.assertEqual(lock.losses, 0)
        self.assertTrue(lock.ok)

    def test_freeze_ignores_landing_lost(self) -> None:
        """LOST after freeze (landing) does not fail the hold check."""
        lock = LockHold()
        lock.on_state(TRACK_LOCKED)
        lock.on_state(TRACK_LOCKED)
        lock.freeze()
        lock.on_state(TRACK_COASTING)
        lock.on_state(TRACK_LOST)
        self.assertEqual(lock.losses, 0)
        self.assertTrue(lock.ok)
        self.assertEqual(lock.snapshot()["locked_frac"], 1.0)


if __name__ == "__main__":
    unittest.main()
