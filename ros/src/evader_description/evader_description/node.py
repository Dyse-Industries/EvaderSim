"""Vehicle description: a vehicle's URDF and model set as parameters and a latched topic.

``VehicleDescription`` attaches to an existing node (e.g., a vehicle's goal server), builds
``urdf/<robot>.urdf.xacro``, publishes the URDF latched on ``robot_description``, declares
each model in its set as a string parameter (with URDF-derived fields applied via
``FROM_URDF``), and publishes all ready models latched on ``description/models``. Parameter
updates re-publish ``description/models``. When ``camera_info_topic`` is set, incoming
``CameraInfo`` messages sync the ``camera`` model parameter and re-publish on change.
"""

from __future__ import annotations

import json
from collections.abc import Callable, Iterable
from pathlib import Path

import rclpy
import xacro
from ament_index_python.packages import get_package_share_directory
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String

from evader_py.estimation.description import led_disk_radius, rover_geometry_from_urdf
from evader_py.perception.model import CameraParams
from evader_ros.qos import LATCHED

SHARE = Path(get_package_share_directory("evader_description"))


def rover_from_urdf(urdf: str, params: dict) -> None:
    """Beacon height: ``base_link`` above ``base_footprint``."""
    params["beacon_height_m"] = rover_geometry_from_urdf(urdf)[1]


def beacon_from_urdf(urdf: str, params: dict) -> None:
    """LED layout (the ``led_<i>`` links) and LED disk radius."""
    params["leds_beacon_m"] = rover_geometry_from_urdf(urdf)[0].tolist()
    params["led_radius_m"] = led_disk_radius(urdf)


FROM_URDF: dict[str, Callable[[str, dict], None]] = {
    "rover": rover_from_urdf,
    "beacon": beacon_from_urdf,
}


def asset_path(robot: str, name: str) -> Path:
    """Model ``name``'s file; ``rover`` is per robot (``evadersim_rover_heavy`` -> ``rover_heavy``)."""
    stem = robot.removeprefix("evadersim_") if name == "rover" else name
    return SHARE / "assets" / f"{stem}.json"


def all_models() -> tuple[str, ...]:
    """Model names in ``assets/``, with the per-robot rover files as the one ``rover`` model."""
    stems = (p.stem for p in (SHARE / "assets").glob("*.json"))
    return tuple(sorted({"rover" if s.startswith("rover_") else s for s in stems}))


class VehicleDescription:
    """Publishes a vehicle's URDF and model set on ``node``'s namespace."""

    def __init__(
        self,
        node: Node,
        robot: str,
        models: Iterable[str] | None = None,
        *,
        camera_info_topic: str | None = None,
    ) -> None:
        """Build the URDF, declare the requested models on ``node``, and publish them latched."""
        self._node = node
        urdf = xacro.process_file(str(SHARE / "urdf" / f"{robot}.urdf.xacro")).toxml()
        self.urdf_pub = node.create_publisher(String, "robot_description", LATCHED)
        self.urdf_pub.publish(String(data=urdf))

        model_names = tuple(models) if models is not None else all_models()
        self._model_names: frozenset[str] = frozenset(model_names)
        self._values: dict[str, str] = {}

        for name in model_names:
            asset = asset_path(robot, name)
            if asset.is_file():
                params = json.loads(asset.read_text(encoding="utf-8"))
                if name in FROM_URDF:
                    FROM_URDF[name](urdf, params)
                text = json.dumps(params)
                self._values[name] = text
                node.declare_parameter(name, text)
            else:
                if name == "rover":
                    raise FileNotFoundError(f"no rover model for robot {robot!r}: {asset}")
                node.declare_parameter(name, "")

        self._models_pub = node.create_publisher(String, "description/models", LATCHED)
        self._publish_models()
        node.add_on_set_parameters_callback(self._on_set_parameters)
        self._last_cam_key: tuple[int, int, float, float, float, float] | None = None

        if camera_info_topic:
            node.create_subscription(CameraInfo, camera_info_topic, self._on_camera_info, 10)

    def _publish_models(self) -> None:
        if self._values:
            self._models_pub.publish(String(data=json.dumps(self._values)))

    def _on_set_parameters(self, params: list[Parameter]) -> SetParametersResult:
        changed = False
        for param in params:
            if param.name in self._model_names and param.type_ == Parameter.Type.STRING:
                text = str(param.value)
                if text and self._values.get(param.name) != text:
                    self._values[param.name] = text
                    changed = True
        if changed:
            self._publish_models()
        return SetParametersResult(successful=True)

    def _on_camera_info(self, msg: CameraInfo) -> None:
        """Sync the ``camera`` model with incoming ``CameraInfo`` intrinsics."""
        k = msg.k
        key = (int(msg.width), int(msg.height), float(k[0]), float(k[4]), float(k[2]), float(k[5]))
        if key == self._last_cam_key:
            return
        self._last_cam_key = key
        text = CameraParams(
            width_px=key[0],
            height_px=key[1],
            fx=key[2],
            fy=key[3],
            cx=key[4],
            cy=key[5],
        ).to_json()
        if self._values.get("camera") == text:
            return
        self._node.set_parameters([Parameter("camera", Parameter.Type.STRING, text)])


class DescriptionNode(Node):
    """Standalone node wrapper around ``VehicleDescription`` (used by bag replay)."""

    def __init__(self) -> None:
        """Declare ``robot`` and attach ``VehicleDescription``."""
        super().__init__("description")
        robot = self.declare_parameter("robot", Parameter.Type.STRING).value
        self.description = VehicleDescription(self, robot)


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
