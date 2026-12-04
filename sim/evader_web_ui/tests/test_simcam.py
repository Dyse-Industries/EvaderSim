"""Framing math for the live Gazebo sim camera."""

import math
import unittest

from evader_web_ui.simcam import framing_pose, rpy_to_quat


class Framing(unittest.TestCase):
    """Camera pose keeps both vehicles ahead and far enough away."""

    def test_default_when_no_models(self) -> None:
        """No poses yield the wide default overlook."""
        _x, _y, z, roll, pitch, _yaw = framing_pose(None, None)
        self.assertEqual(roll, 0.0)
        self.assertGreater(z, 5.0)
        self.assertLess(pitch, 0.0)

    def test_frames_quad_and_car(self) -> None:
        """With both models, the camera looks toward their midpoint from outside."""
        iris = (0.0, 0.0, 20.0)
        car = (0.0, 10.0, 0.1)
        x, y, z, _roll, pitch, yaw = framing_pose(iris, car)
        mx, my, mz = 0.0, 5.0, 10.05
        # Camera is away from the midpoint and above the scene.
        self.assertGreater(math.hypot(x - mx, y - my), 10.0)
        self.assertGreater(z, mz)
        # Look direction points roughly at the midpoint.
        dx, dy, dz = mx - x, my - y, mz - z
        self.assertAlmostEqual(yaw, math.atan2(dy, dx), places=6)
        self.assertAlmostEqual(pitch, math.atan2(dz, math.hypot(dx, dy)), places=6)
        self.assertLess(pitch, 0.0)

    def test_quat_identity(self) -> None:
        """Zero RPY is the unit quaternion."""
        self.assertEqual(rpy_to_quat(0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))


if __name__ == "__main__":
    unittest.main()
