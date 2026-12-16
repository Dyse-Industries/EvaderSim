"""Each model's JSON from a description node's latched ``~/models`` topic."""

from __future__ import annotations

import json
from collections.abc import Callable

from rclpy.callback_groups import CallbackGroup
from rclpy.node import Node
from std_msgs.msg import String

from evader_ros.qos import LATCHED


class Ros2ModelParamClient:
    """Subscribes to ``<server>/models`` (latched) and dispatches per-model updates."""

    def __init__(
        self,
        node: Node,
        server: str = "/ugv/description",
        *,
        callback_group: CallbackGroup | None = None,
    ) -> None:
        """Subscribe to ``<server>/models`` with latched QoS."""
        self._logger = node.get_logger()
        self._values: dict[str, str] = {}
        self._callbacks: dict[str, list[Callable[[str], None]]] = {}
        topic = f"{server.rstrip('/')}/models"
        node.create_subscription(
            String, topic, self._on_models, LATCHED, callback_group=callback_group
        )

    def get(self, model: str) -> str | None:
        """The latest JSON of ``model``, or None before it arrives."""
        return self._values.get(model)

    def on_update(self, model: str, callback: Callable[[str], None]) -> None:
        """Call ``callback(json)`` with each value of ``model``."""
        self._callbacks.setdefault(model, []).append(callback)
        if model in self._values:
            callback(self._values[model])

    def _on_models(self, msg: String) -> None:
        try:
            models = json.loads(msg.data)
        except ValueError as exc:
            self._logger.error(f"invalid models payload: {exc}")
            return
        if not isinstance(models, dict):
            return
        for model, text in models.items():
            if not isinstance(text, str) or self._values.get(model) == text:
                continue
            self._values[model] = text
            for callback in self._callbacks.get(model, ()):
                try:
                    callback(text)
                except (KeyError, TypeError, ValueError) as exc:
                    self._logger.error(f"model {model} rejected: {exc}")
