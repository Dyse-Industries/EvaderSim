"""Framing math for the live Gazebo sim camera."""

import math
import unittest

from evadersim_py.gz.spectator_camera import framing_pose, rpy_to_quat


class Framing(unittest.TestCase):
    """Camera stays above the drone, to its left, looking down at both."""

    def test_default_when_no_models(self) -> None:
        """No poses yield a high overlook pitched down at the pad."""
        _x, _y, z, roll, pitch, _yaw = framing_pose(None, None)
        self.assertEqual(roll, 0.0)
        self.assertGreater(z, 15.0)
        # Gazebo: positive pitch aims the camera down.
        self.assertGreater(pitch, math.radians(40.0))

    def test_frames_quad_and_rover(self) -> None:
        """Camera is above and left of the quad, looking at the midpoint."""
        quad = (0.0, 0.0, 20.0)
        rover = (0.0, 10.0, 0.1)
        x, y, z, _roll, pitch, yaw = framing_pose(quad, rover)
        mx, my, mz = 0.0, 5.0, 10.05
        # Above the flying quad, not below its altitude.
        self.assertGreater(z, quad[2] + 5.0)
        # To the left of quad→rover (facing +Y ⇒ left is -X).
        self.assertLess(x, quad[0] - 5.0)
        # Yaw aligns with the horizontal look vector; pitch looks down at the midpoint.
        dx, dy, dz = mx - x, my - y, mz - z
        self.assertAlmostEqual(yaw, math.atan2(dy, dx), places=6)
        self.assertAlmostEqual(pitch, math.atan2(-dz, math.hypot(dx, dy)), places=6)
        self.assertGreater(pitch, math.radians(30.0))

    def test_quat_identity(self) -> None:
        """Zero RPY is the unit quaternion."""
        self.assertEqual(rpy_to_quat(0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))


if __name__ == "__main__":
    unittest.main()
