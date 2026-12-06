"""FPV display attitude prestep (derotate before LED CoM crop)."""

from __future__ import annotations

import math
import unittest

import numpy as np

from evader_operator.fpv_bore_mux import derotate_downward
from evader_py.geom.pinhole_frames import body_rotation, optical_mount


class DerotateDownward(unittest.TestCase):
    """derotate_downward identity, passthrough, and lean warp."""

    def test_disabled_returns_input(self) -> None:
        """Disabled path returns the same array object."""
        img = np.zeros((40, 80, 3), dtype=np.uint8)
        img[10, 20] = 255
        out, smooth = derotate_downward(
            img,
            np.eye(3),
            optical_mount(0.0, math.pi / 2.0, 0.0),
            500.0,
            500.0,
            39.5,
            19.5,
            enabled=False,
        )
        self.assertIs(out, img)
        self.assertIsNone(smooth)

    def test_missing_attitude_returns_input(self) -> None:
        """Missing attitude returns the same array object."""
        img = np.zeros((40, 80, 3), dtype=np.uint8)
        out, _ = derotate_downward(
            img,
            None,
            optical_mount(0.0, math.pi / 2.0, 0.0),
            500.0,
            500.0,
            39.5,
            19.5,
        )
        self.assertIs(out, img)

    def test_level_hover_leaves_image_nearly_unchanged(self) -> None:
        """Level base is a no-op warp."""
        img = np.zeros((40, 80, 3), dtype=np.uint8)
        img[20, 40] = 255
        mount = optical_mount(0.0, math.pi / 2.0, 0.0)
        # Level base: identity ENU.
        out, _ = derotate_downward(
            img, np.eye(3), mount, 500.0, 500.0, 39.5, 19.5, enabled=True, ref="nadir"
        )
        self.assertEqual(out.shape, img.shape)
        self.assertTrue(np.array_equal(out, img))

    def test_lean_moves_a_marked_pixel(self) -> None:
        """Non-zero lean redistributes a marked pixel."""
        img = np.zeros((80, 80, 3), dtype=np.uint8)
        img[40, 40] = 255
        mount = optical_mount(0.0, math.pi / 2.0, 0.0)
        # Pitch the body so optical lean is non-zero.
        R_base = body_rotation(0.0, math.radians(10.0), 0.0)
        out, _ = derotate_downward(
            img, R_base, mount, 500.0, 500.0, 39.5, 39.5, enabled=True, ref="nadir"
        )
        self.assertEqual(out.shape, img.shape)
        # Warp should redistribute the bright pixel; exact locus depends on mount.
        self.assertFalse(np.array_equal(out, img))


if __name__ == "__main__":
    unittest.main()
