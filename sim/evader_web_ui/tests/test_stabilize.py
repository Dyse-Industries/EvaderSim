"""LED CoM centering for FPV bore views."""

import unittest

import numpy as np

from evader_web_ui.stabilize import center_crop, led_com


class Stabilize(unittest.TestCase):
    """LED CoM and padded crop keep the beacon at the image centre."""

    def test_led_com_of_bright_blobs(self) -> None:
        """Area-weighted CoM of bright blobs is returned."""
        img = np.zeros((40, 80, 3), dtype=np.uint8)
        img[8:12, 18:22] = 255
        img[28:32, 58:62] = 255
        com = led_com(img, threshold=200, min_area=4)
        self.assertIsNotNone(com)
        u, v = com
        self.assertAlmostEqual(u, 40.0, places=0)
        self.assertAlmostEqual(v, 20.0, places=0)

    def test_led_com_none_when_dark(self) -> None:
        """No bright pixels yields None."""
        self.assertIsNone(led_com(np.zeros((20, 20, 3), dtype=np.uint8), threshold=200))

    def test_center_crop_maps_target_to_middle(self) -> None:
        """After crop+resize, the marked pixel sits at the image centre."""
        img = np.zeros((40, 80, 3), dtype=np.uint8)
        img[10, 20] = (0, 255, 0)
        out = center_crop(img, (20.0, 10.0), crop_frac=0.5)
        self.assertEqual(out.shape, img.shape)
        cy, cx = 20, 40
        self.assertTrue(np.any(out[cy - 1 : cy + 2, cx - 1 : cx + 2, 1] > 0))

    def test_center_crop_pads_near_border(self) -> None:
        """A CoM near the border still maps to the output centre."""
        img = np.zeros((40, 80, 3), dtype=np.uint8)
        img[2, 2] = (255, 255, 255)
        out = center_crop(img, (2.0, 2.0), crop_frac=0.5)
        self.assertTrue(np.any(out[19:22, 39:42] > 0))


if __name__ == "__main__":
    unittest.main()
