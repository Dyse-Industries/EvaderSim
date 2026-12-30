"""The description node holds the robot name and publishes that robot's URDF."""

from __future__ import annotations

import pytest

rclpy = pytest.importorskip("rclpy")

from evader_description.node import DescriptionNode  # noqa: E402
from rclpy.exceptions import ParameterUninitializedException  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402


@pytest.fixture(autouse=True)
def _ros() -> None:
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.mark.parametrize("robot", ["rover", "rover_heavy", "quad"])
def test_description_holds_the_robot_name(robot: str) -> None:
    """The node starts for every robot and keeps its name in ``robot``."""
    node = DescriptionNode(parameter_overrides=[Parameter("robot", value=robot)])
    assert node.get_parameter("robot").value == robot
    node.destroy_node()


def test_description_needs_a_robot() -> None:
    """There is no default robot."""
    with pytest.raises(ParameterUninitializedException):
        DescriptionNode()
