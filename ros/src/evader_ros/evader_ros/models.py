"""Latched ``~/models``: the JSON of every model a node is running with."""

from __future__ import annotations

import json

from rclpy.node import Node
from std_msgs.msg import String

from evader_py.evader_model import EvaderModel
from evader_ros.qos import LATCHED


class ModelRecord:
    """Publishes ``{model: params}`` on ``~/models`` each time the node applies a model."""

    def __init__(self, node: Node) -> None:
        """Create the latched publisher; nothing is published until the first record."""
        self._pub = node.create_publisher(String, "~/models", LATCHED)
        self._models: dict[str, object] = {}

    def record(self, name: str, params: EvaderModel) -> None:
        """Publish every model with ``name`` now set to ``params``."""
        self._models[name] = json.loads(params.model_dump_json())
        self._pub.publish(String(data=json.dumps(self._models)))
