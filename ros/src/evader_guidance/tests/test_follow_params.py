"""Follow parameters on /uav/goal_server: one checked swap per change."""

from __future__ import annotations

import unittest
from unittest.mock import MagicMock

import pytest

pytest.importorskip("rclpy")

import rclpy
from rclpy.parameter import Parameter

from evader_guidance.uav_goal_server import UavGoalServer
from evader_py.guidance import spectate as law


class FollowParamsTest(unittest.TestCase):
    """A valid change is the next follow command. A rejected one changes nothing."""

    @classmethod
    def setUpClass(cls) -> None:
        """One goal server on the bring-up defaults. The test does not spin."""
        cls._inited = not rclpy.ok()
        if cls._inited:
            rclpy.init(args=["--ros-args", "-p", "battery_low_fraction:=0.2"])
        cls.node = UavGoalServer(parameter_overrides=[Parameter("robot", value="quad")])

    @classmethod
    def tearDownClass(cls) -> None:
        """Destroy the node, then the context this class started."""
        cls.node.destroy_node()
        if cls._inited and rclpy.ok():
            rclpy.shutdown()

    def test_a_height_change_is_the_next_command_and_a_bad_one_is_refused(self) -> None:
        """follow.height_m 14 moves z_m to 14 and vz to -1. A zero height keeps the previous controller."""
        node = self.node
        quad = law.QuadState(0.0, 0.0, 20.0, 0.0, 0.0, 0.0)
        rover = law.RoverEstimate(0.0, 0.0, 0.0, 0.0)
        cmd = node.follow._spectator.step(rover, quad, 0.0)
        self.assertEqual(cmd.z_m, 20.0)
        self.assertEqual(cmd.vz, 0.0)
        result = node.set_parameters([Parameter("follow.height_m", Parameter.Type.DOUBLE, 14.0)])
        self.assertTrue(result[0].successful)
        cmd = node.follow._spectator.step(rover, quad, 0.0)
        self.assertEqual(cmd.z_m, 14.0)
        self.assertEqual(cmd.vz, -1.0)
        before = node.follow._spectator
        result = node.set_parameters([Parameter("follow.height_m", Parameter.Type.DOUBLE, 0.0)])
        self.assertFalse(result[0].successful)
        self.assertIs(node.follow._spectator, before)
        self.assertEqual(node.get_parameter("follow.height_m").value, 14.0)

    def test_no_target_is_sent_for_a_lost_or_old_estimate(self) -> None:
        """A fresh estimate is sent. A LOST track or an estimate older than stale_s is not."""
        follow = self.node.follow
        uav, now, rover = follow._uav, follow._now_s, law.RoverEstimate(1.0, 2.0, 0.0, 1.0)
        stale_s = self.node.get_parameter("follow.stale_s").value
        try:
            for lost, age_s, sent in ((False, 0.0, 1), (True, 0.0, 0), (False, stale_s + 1.0, 0)):
                follow._uav = MagicMock()
                follow._uav.local_enu_to_global.return_value = (0.0, 0.0, 0.0)
                follow._now_s = lambda: 1000.0
                follow._last_cmd_s = 0.0
                self.node.track._lost = lost
                follow._rover = (rover, 1000.0 - age_s)
                follow._send_follow()
                self.assertEqual(follow._uav.send_follow_target.call_count, sent)
        finally:
            follow._uav, follow._now_s, follow._rover = uav, now, None
            self.node.track._lost = False

    def test_bad_setpoint_rate_is_refused(self) -> None:
        """Non-positive setpoint_rate_hz is rejected."""
        result = self.node.set_parameters(
            [Parameter("setpoint_rate_hz", Parameter.Type.DOUBLE, 0.0)]
        )
        self.assertFalse(result[0].successful)
