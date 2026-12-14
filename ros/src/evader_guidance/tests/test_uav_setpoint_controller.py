"""Follow height, coast, and trail are the setpoint controller's parameters."""

from __future__ import annotations

import unittest

import pytest

pytest.importorskip("rclpy")

import rclpy
from rclpy.lifecycle import LifecycleState, TransitionCallbackReturn
from rclpy.parameter import Parameter

from evader_guidance.uav_setpoint_controller import UavSetpointController
from evader_py.guidance import viewing_follow as law

_GAINS = {
    "kp": 0.5,
    "kff": 1.0,
    "kz": 0.5,
    "height_m": 20.0,
    "coast_height_m": 20.0,
    "v_max": 10.0,
    "vz_max": 1.0,
    "k_yaw": 0.5,
    "yaw_rate_max": 1.0,
    "stale_s": 30.0,
    "max_command_rate_hz": 200.0,
}


class SetpointFollowTest(unittest.TestCase):
    """A change on this node is the height of the next follow command."""

    @classmethod
    def setUpClass(cls) -> None:
        """One controller. The test calls configure and does not spin."""
        cls._inited = not rclpy.ok()
        if cls._inited:
            rclpy.init()
        cls.node = UavSetpointController()

    @classmethod
    def tearDownClass(cls) -> None:
        """Destroy the node, then the context this class started."""
        cls.node.destroy_node()
        if cls._inited and rclpy.ok():
            rclpy.shutdown()

    def test_a_height_change_is_the_next_command(self) -> None:
        """After configure, a new follow.height_m changes the vertical command."""
        node = self.node
        node.set_parameters(
            [
                *[
                    Parameter(f"follow.{name}", Parameter.Type.DOUBLE, value)
                    for name, value in _GAINS.items()
                ],
                Parameter("follow.trail_m", Parameter.Type.DOUBLE_ARRAY, [0.0, 0.0]),
            ]
        )
        state = LifecycleState(state_id=1, label="unconfigured")
        self.assertEqual(node.on_configure(state), TransitionCallbackReturn.SUCCESS)
        self.assertEqual(node.gains.height_m, 20.0)
        self.assertEqual(node.coast_height_m, 20.0)
        quad = law.QuadState(0.0, 0.0, 20.0, 0.0, 0.0, 0.0)
        rover = law.RoverEstimate(0.0, 0.0, 0.0, 0.0)
        self.assertEqual(law.follow_command(rover, quad, node.gains).vz, 0.0)
        result = node.set_parameters([Parameter("follow.height_m", Parameter.Type.DOUBLE, 14.0)])
        self.assertTrue(result[0].successful)
        self.assertEqual(node.gains.height_m, 14.0)
        self.assertEqual(law.follow_command(rover, quad, node.gains).vz, -1.0)
