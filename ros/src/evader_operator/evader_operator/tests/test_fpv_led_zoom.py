"""LED CoM centering for FPV bore views."""

import math
import unittest

import numpy as np

from evader_operator.fpv_led_zoom import (
    ZoomCenter,
    center_crop,
    focal_px,
    image_rate_from_rel_enu,
    led_com,
)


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

    def test_led_com_accepts_single_pixel_when_min_area_one(self) -> None:
        """RGB-scale disks can be 1–3 px; min_area=1 still returns a CoM."""
        img = np.zeros((20, 20, 3), dtype=np.uint8)
        img[7, 11] = 255
        self.assertEqual(led_com(img, threshold=200, min_area=1), (11.0, 7.0))
        self.assertIsNone(led_com(img, threshold=200, min_area=4))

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


class RelativeImageRate(unittest.TestCase):
    """ENU relative velocity projects into nadir pixel rates."""

    def test_eastbound_at_yaw_zero_moves_up_in_image(self) -> None:
        """Car moving east of a yaw-0 quad drifts toward the top of the frame."""
        du, dv = image_rate_from_rel_enu(2.0, 0.0, 0.0, 20.0, 500.0, 500.0)
        self.assertAlmostEqual(du, 0.0)
        self.assertAlmostEqual(dv, -50.0)

    def test_northbound_at_yaw_zero_moves_left_in_image(self) -> None:
        """Car moving north of a yaw-0 quad drifts toward the left of the frame."""
        du, dv = image_rate_from_rel_enu(0.0, 2.0, 0.0, 20.0, 500.0, 500.0)
        self.assertAlmostEqual(du, -50.0)
        self.assertAlmostEqual(dv, 0.0)

    def test_focal_from_hfov(self) -> None:
        """Fx matches the pinhole half-width over tan(half FOV)."""
        self.assertAlmostEqual(focal_px(640, math.radians(60.0)), 320.0 / math.tan(math.pi / 6.0))


class ZoomCenterFilter(unittest.TestCase):
    """EMA zoom centre with relative-velocity lead."""

    def test_seeds_on_first_measurement(self) -> None:
        """First fix becomes the filtered centre."""
        z = ZoomCenter(alpha=0.12, lead_s=0.0)
        self.assertEqual(z.update((40.0, 20.0), now=0.0), (40.0, 20.0))

    def test_ema_lags_toward_new_measurement(self) -> None:
        """Small alpha moves only a fraction of the way each update."""
        z = ZoomCenter(alpha=0.25, lead_s=0.0)
        z.update((0.0, 0.0), now=0.0)
        u, v = z.update((100.0, 40.0), now=0.1)
        self.assertAlmostEqual(u, 25.0)
        self.assertAlmostEqual(v, 10.0)

    def test_miss_clears_centre_when_hold_zero(self) -> None:
        """Absent LED clears immediately when hold_s is zero."""
        z = ZoomCenter(alpha=0.12, lead_s=0.0, hold_s=0.0)
        z.update((30.0, 15.0), now=1.0)
        self.assertIsNone(z.update(None, now=1.0))

    def test_miss_holds_then_clears(self) -> None:
        """Absent LED keeps the last centre until hold_s, then clears."""
        z = ZoomCenter(alpha=0.12, lead_s=0.0, hold_s=0.4)
        z.update((30.0, 15.0), now=1.0)
        self.assertEqual(z.update(None, now=1.2), (30.0, 15.0))
        self.assertIsNone(z.update(None, now=1.41))

    def test_lead_offsets_returned_centre(self) -> None:
        """Returned centre advances by lead_s times the relative image rate."""
        z = ZoomCenter(alpha=1.0, lead_s=0.5)
        u, v = z.update((100.0, 200.0), now=0.0, uv_rate=(10.0, -4.0))
        self.assertAlmostEqual(u, 105.0)
        self.assertAlmostEqual(v, 198.0)

    def test_nonfinite_rate_does_not_poison_centre(self) -> None:
        """NaN relative rate is ignored so the crop centre stays finite."""
        z = ZoomCenter(alpha=1.0, lead_s=0.5)
        u, v = z.update((100.0, 200.0), now=0.0, uv_rate=(float("nan"), 1.0))
        self.assertTrue(math.isfinite(u) and math.isfinite(v))
        self.assertAlmostEqual(u, 100.0)
        self.assertAlmostEqual(v, 200.0)


if __name__ == "__main__":
    unittest.main()
