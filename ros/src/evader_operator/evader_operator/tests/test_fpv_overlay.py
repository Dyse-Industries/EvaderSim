"""Tests for FPV image annotation overlays."""

import unittest

import numpy as np

from evader_operator.fpv_overlay import annotate


class Annotate(unittest.TestCase):
    """Overlay helpers leave geometry intact and mark the requested features."""

    def test_label_and_seam_change_pixels(self) -> None:
        """A state word and seam alter the copy without touching the source."""
        src = np.zeros((80, 160, 3), dtype=np.uint8)
        src[:] = (10, 20, 30)
        out = annotate(
            src,
            label="LOCKED",
            seam_y=40,
            points=[(40, 20)],
            boxes=[(5, 5, 20, 15)],
        )
        self.assertEqual(src.dtype, out.dtype)
        self.assertEqual(src.shape, out.shape)
        self.assertTrue(np.array_equal(src[0, 0], (10, 20, 30)))
        self.assertFalse(np.array_equal(src, out))
        self.assertGreater(int(out[8, 4:48].sum()), int(src[8, 4:48].sum()))
        self.assertGreater(int(out[40].sum()), int(src[40].sum()))
        # The word stays in the corner; the far edge is the untouched frame.
        self.assertTrue(np.array_equal(out[6, -8:], src[6, -8:]))

    def test_rejects_non_rgb(self) -> None:
        """Mono frames are rejected."""
        with self.assertRaises(ValueError):
            annotate(np.zeros((8, 8), dtype=np.uint8), label="x")


if __name__ == "__main__":
    unittest.main()
