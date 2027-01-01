"""Names the vehicle: owns the ``robot`` and ``terrain`` parameters and publishes that robot's URDF."""

from __future__ import annotations

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String

from evader_py.estimation.description import model_urdf_text
from evader_ros.qos import LATCHED


class DescriptionNode(Node):
    """Replay's stand-in for a goal server: other nodes read its parameters once at startup."""

    def __init__(self, **node_kwargs: object) -> None:
        """Declare ``robot`` and ``terrain``, and publish its URDF latched on ``robot_description``."""
        super().__init__("description", **node_kwargs)
        self.declare_parameter("robot", Parameter.Type.STRING)
        self.declare_parameter("terrain", Parameter.Type.STRING)  # unset for the quad
        robot = self.get_parameter("robot").value
        self._urdf_pub = self.create_publisher(String, "robot_description", LATCHED)
        self._urdf_pub.publish(String(data=model_urdf_text(robot)))


def main(args: list[str] | None = None) -> None:
    """Spin the standalone description node."""
    rclpy.init(args=args)
    node = DescriptionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
