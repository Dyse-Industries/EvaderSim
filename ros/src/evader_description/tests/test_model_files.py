"""Each robot publishes the rover model from its own asset file in evader_py."""

from __future__ import annotations

import json
from typing import Any

import pytest

pytest.importorskip("rclpy")

from evader_description.node import VehicleDescription

from evader_py.estimation.description import PARAMS_DIR


class _Publisher:
    def __init__(self) -> None:
        self.sent: list[Any] = []

    def publish(self, msg: Any) -> None:
        self.sent.append(msg)


class _Node:
    """The few ``Node`` calls ``VehicleDescription`` makes."""

    def __init__(self) -> None:
        self.params: dict[str, str] = {}
        self.publishers_by_topic: dict[str, _Publisher] = {}

    def create_publisher(self, _type: Any, topic: str, _qos: Any) -> _Publisher:
        return self.publishers_by_topic.setdefault(topic, _Publisher())

    def declare_parameter(self, name: str, value: str) -> None:
        self.params[name] = value

    def add_on_set_parameters_callback(self, _callback: Any) -> None:
        pass


@pytest.mark.parametrize("models", [("rover", "beacon"), None])
@pytest.mark.parametrize(
    ("robot", "asset"),
    [("rover", "rover.json"), ("rover_heavy", "rover_heavy.json")],
)
def test_robot_publishes_its_own_rover_file(
    robot: str, asset: str, models: tuple[str, ...] | None
) -> None:
    """The published ``rover`` model is the robot's file, with only beacon height from its URDF."""
    node = _Node()
    VehicleDescription(node, robot, models=models)  # type: ignore[arg-type]
    published = json.loads(node.publishers_by_topic["description/models"].sent[-1].data)
    assert set(published) == {"rover", "beacon"}
    rover = json.loads(published["rover"])
    expected = json.loads((PARAMS_DIR / asset).read_text(encoding="utf-8"))
    rover.pop("beacon_height_m")
    expected.pop("beacon_height_m")
    assert rover == expected


def test_quad_loads_without_a_rover_model() -> None:
    """The quad's description needs no rover file."""
    node = _Node()
    VehicleDescription(node, "quad", models=("camera",))  # type: ignore[arg-type]
    assert node.params == {"camera": ""}
