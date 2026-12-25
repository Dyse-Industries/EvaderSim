"""Unit tests for the rover playback schedule."""

from __future__ import annotations

import math
import unittest

from evader_py.goals import GoalBuilder, enu_drive
from evader_py.guidance.playback import playback_schedule
from evader_py.vehicles.rover import RoverParams


class DrivePlaybackTest(unittest.TestCase):
    """Segment course, stick command, and duration from [x, y, v] samples."""

    def test_straight_segment_holds_zero_steer(self) -> None:
        """An east leg aligned with the spawn course commands zero steer."""
        p = RoverParams()
        seg = playback_schedule([0.0, 2.0], [0.0, 0.0], [1.0, 1.0], 0.0)[0]
        self.assertEqual(seg.index, 1)
        self.assertAlmostEqual(seg.course_rad, 0.0)
        self.assertAlmostEqual(seg.steer, 0.0)
        self.assertAlmostEqual(seg.throttle, 1.0 / p.top_speed_mps)
        self.assertAlmostEqual(seg.duration_s, 2.0)

    def test_off_heading_leg_steers_toward_the_chord(self) -> None:
        """A sample 45 degrees off the nose is that direction at the chord speed."""
        p = RoverParams(max_steer_rad=1.2)
        seg = playback_schedule([0.0, 1.0], [0.0, 1.0], [1.0, 1.0], 0.0, p)[0]
        self.assertAlmostEqual(seg.course_rad, math.pi / 4.0)
        self.assertAlmostEqual(seg.duration_s, math.sqrt(2.0))
        self.assertAlmostEqual(seg.steer, (math.pi / 4.0) / p.max_steer_rad)
        self.assertAlmostEqual(seg.throttle, 1.0 / p.top_speed_mps)

    def test_each_leg_uses_the_chord_direction_and_speed(self) -> None:
        """Duration is the straight chord at the sample speed. Course is the chord."""
        xs, ys, vs = [0.0, 3.0, 5.0, 6.0], [0.0, 1.0, 3.0, 6.0], [1.0, 1.0, 1.5, 1.0]
        segments = playback_schedule(xs, ys, vs, 0.0)
        self.assertEqual(len(segments), 3)
        for i, seg in enumerate(segments):
            chord = math.hypot(xs[i + 1] - xs[i], ys[i + 1] - ys[i])
            bearing = math.atan2(ys[i + 1] - ys[i], xs[i + 1] - xs[i])
            self.assertAlmostEqual(seg.course_rad, bearing)
            self.assertAlmostEqual(seg.duration_s, chord / vs[i + 1])
            self.assertGreater(seg.throttle, 0.0)

    def test_rejects_non_positive_speed(self) -> None:
        """A non-positive sample speed is rejected."""
        with self.assertRaises(ValueError):
            playback_schedule([0.0, 1.0], [0.0, 0.0], [1.0, 0.0], 0.0)

    def test_sample_behind_the_nose_reverses(self) -> None:
        """A sample straight behind the nose is zero steer and a negative throttle."""
        p = RoverParams()
        seg = playback_schedule([0.0, -1.0], [0.0, 0.0], [1.0, 1.0], 0.0)[0]
        self.assertAlmostEqual(seg.steer, 0.0)
        self.assertAlmostEqual(seg.throttle, -1.0 / p.top_speed_mps)
        self.assertAlmostEqual(seg.duration_s, 1.0)
        self.assertAlmostEqual(abs(seg.course_rad), math.pi)

    def test_track_shapes_are_commands(self) -> None:
        """The track rectangle, seed-0 asterisk, and figure8 are speeds and directions, not a plan."""
        pose = {"n": 3.0, "e": 0.0, "yaw_deg": 0.0}
        for shape, seed in (("rectangle", 0), ("asterisk", 0), ("figure8", 0)):
            goals = GoalBuilder.guidance(shape, "small", "nominal", pose=pose, seed=seed)
            trajectory = next(
                goal["content"]["trajectory"] for goal in goals if goal["name"] == "drive_path"
            )
            east, north, speeds, course = enu_drive(pose, trajectory, float(trajectory[0][2]))
            with self.subTest(shape=shape):
                segments = playback_schedule(east, north, speeds, course)
                self.assertGreater(len(segments), 0)
        asterisk = GoalBuilder.guidance("asterisk", "small", "nominal", pose=pose, seed=0)
        trajectory = next(
            goal["content"]["trajectory"] for goal in asterisk if goal["name"] == "drive_path"
        )
        east, north, speeds, course = enu_drive(pose, trajectory, float(trajectory[0][2]))
        self.assertTrue(
            any(seg.throttle < 0.0 for seg in playback_schedule(east, north, speeds, course))
        )
