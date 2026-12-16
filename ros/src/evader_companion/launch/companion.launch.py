#!/usr/bin/env python
"""Companion graph. Sim and field share one parameter file.

``config`` selects the mavlink router, the Gazebo bridge, the operator transport,
and the clock. A sim launch sets ``use_sim_time``. A field launch leaves the
system clock.
"""

import os
import time
from pathlib import Path

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from evader_operator.shutdown_hold import HOLD_S, WRAPPER_PREFIX

_HOLD_CMD = WRAPPER_PREFIX.split()
_HOLD_TIMEOUT = str(int(HOLD_S))


def _companion_yaml() -> Path:
    """The one parameter file, installed beside this launch file."""
    return Path(get_package_share_directory("evader_companion")) / "config" / "companion.yaml"


def _use_sim_time() -> dict:
    """True when ``config`` is sim. Field leaves the parameter false."""
    return {
        "use_sim_time": ParameterValue(
            PythonExpression(["'", LaunchConfiguration("config"), "' == 'sim'"]),
            value_type=bool,
        )
    }


def _env(name: str, fallback: str) -> str:
    """Launch-argument default from the environment evadersim sets. Blank keeps the fallback."""
    value = os.environ.get(name, "").strip()
    return value or fallback


def gz_bridge(context: LaunchContext) -> list:
    """ros_gz_bridge for sim. An operator session uses the operator bridge file."""
    if context.launch_configurations["config"] != "sim":
        return []
    name = (
        "bridge_operator.yaml"
        if os.environ.get("EVADER_ROS_PROC_ID", "sim") == "sim"
        else "bridge.yaml"
    )
    bridge_dir = Path(get_package_share_directory("evader_companion")) / "config" / "gz_bridge"
    cfg = str(bridge_dir / name)
    env = {
        "GZ_PARTITION": os.environ.get("GZ_PARTITION", "evader"),
        "RMW_FASTRTPS_PUBLICATION_MODE": "ASYNCHRONOUS",
    }
    profile = str(bridge_dir / "fastdds_bridge_images.xml")
    if Path(profile).is_file():
        env["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile
    return [
        ExecuteProcess(
            cmd=[
                *_HOLD_CMD,
                "ros2",
                "run",
                "ros_gz_bridge",
                "parameter_bridge",
                "--ros-args",
                "-p",
                f"config_file:={cfg}",
            ],
            additional_env=env,
            output="screen",
            sigterm_timeout=_HOLD_TIMEOUT,
        )
    ]


def description_path(model: str) -> Path | None:
    """models/<model>/model.urdf in evader_description, or None when it is not there."""
    if not model:
        return None
    try:
        share = Path(get_package_share_directory("evader_description"))
    except PackageNotFoundError:
        return None
    path = share / "models" / model / "model.urdf"
    return path if path.is_file() else None


def mounts(context: LaunchContext) -> list:
    """Static camera mounts for this config, unless the quad's URDF carries them.

    With a quad description, robot_state_publisher puts the camera frames on TF
    (uav/bore_ir_optical and the others). The field mounts are not measured yet.
    """
    quad = context.launch_configurations["quad_model"]
    if description_path(quad) is not None:
        return [LogInfo(msg=[f"companion: camera mounts from the {quad} description"])]
    name = context.launch_configurations["config"]
    path = (
        Path(get_package_share_directory("evader_companion")) / "config" / "mounts" / f"{name}.yaml"
    )
    if not path.exists():
        raise RuntimeError(f"no camera mount calibration for config:={name} ({path})")
    with path.open() as f:
        cams = yaml.safe_load(f)
    out: list = [LogInfo(msg=[f"companion: mounts {path} ({len(cams)} cameras)"])]
    for cam in cams.values():
        x, y, z = cam["xyz"]
        qx, qy, qz, qw = cam["quat_xyzw"]
        out.append(
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                output="screen",
                prefix=WRAPPER_PREFIX,
                sigterm_timeout=_HOLD_TIMEOUT,
                arguments=[
                    "--x",
                    str(x),
                    "--y",
                    str(y),
                    "--z",
                    str(z),
                    "--qx",
                    str(qx),
                    "--qy",
                    str(qy),
                    "--qz",
                    str(qz),
                    "--qw",
                    str(qw),
                    "--frame-id",
                    cam["parent"],
                    "--child-frame-id",
                    cam["child"],
                ],
                parameters=[_use_sim_time()],
            )
        )
    return out


def rover_model(context: LaunchContext) -> str:
    """The rover_model argument, else the description node's robot in the config yaml, else ""."""
    arg = context.launch_configurations["rover_model"]
    if arg:
        return arg
    path = _companion_yaml()
    with path.open() as f:
        cfg = yaml.safe_load(f) or {}
    node = cfg.get("/ugv/description") or {}
    return str((node.get("ros__parameters") or {}).get("robot") or "")


def description_nodes(
    context: LaunchContext, model: str, namespace: str, urdf_topic: str = "robot_description"
) -> list:
    """robot_state_publisher on /<ns>/robot_description (TF frames <ns>/*) + joint states.

    The URDF is the file Gazebo spawns (evader_description). Joint states are all zero:
    nothing measures them in the sim or the field.
    """
    if not model:
        return [
            LogInfo(msg=[f"companion: no {namespace} model, so no /{namespace}/robot_description"])
        ]
    path = description_path(model)
    if path is None:
        return [
            LogInfo(msg=[f"companion: no description for {model} in evader_description (rebuild?)"])
        ]
    params = str(_companion_yaml())
    return [
        LogInfo(msg=[f"companion: /{namespace}/robot_description from {path}"]),
        field_node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            namespace=namespace,
            parameters=[
                params,
                {"robot_description": path.read_text(), "frame_prefix": f"{namespace}/"},
            ],
            remappings=[("robot_description", urdf_topic)],
        ),
        field_node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            name="joint_state_publisher",
            namespace=namespace,
            parameters=[params],
        ),
    ]


def rover_description(context: LaunchContext) -> list:
    """robot_state_publisher + joint_state_publisher for the rover.

    ``/ugv/description`` (hosted on ``ugv_goal_server``'s executor) publishes the URDF on
    ``/ugv/robot_description`` and the rover/beacon models on ``/ugv/description/models``;
    robot_state_publisher's copy is moved aside.
    """
    model = rover_model(context)
    if not model:
        return description_nodes(context, model, "ugv")
    return description_nodes(context, model, "ugv", "robot_state_publisher/robot_description")


def description_node(robot: str, *, respawn: bool = True) -> Node:
    """/ugv/description: builds the robot's xacro and serves the model assets."""
    return field_node(
        package="evader_description",
        executable="description_node",
        name="description",
        namespace="ugv",
        respawn=respawn,
        parameters=[{"robot": robot}],
    )


def quad_description(context: LaunchContext) -> list:
    """robot_state_publisher + joint_state_publisher for the quad.

    ``/uav/description`` (hosted on ``uav_goal_server``'s executor) publishes the URDF on
    ``/uav/robot_description`` and the camera model on ``/uav/description/models``.
    """
    model = context.launch_configurations["quad_model"]
    if not model:
        return description_nodes(context, model, "uav")
    return description_nodes(context, model, "uav", "robot_state_publisher/robot_description")


# RGB streams stay live for the operator. The sim model poses are Foxglove-only. The
# generated IR views (reproduction, semantic image) are left out too: replay draws them
# again from the recorded inputs. The foxglove_debug views need no entry here: their
# /_debug/ topics are hidden, and ros2 bag record skips hidden topics.
_BAG_EXCLUDE = (
    "/uav/bore_ir/reproduction",
    "/uav/bore_ir/semantic_image",
    "/uav/bore_rgb/image_raw",
    "/uav/fwd_rgb/image_raw",
    "/uav/fpv/bore_rgb",
    "/uav/fpv/mux_rgb",
    "/sim/overview/image_raw",
    "/sim/ugv/pose",
    "/sim/uav/pose",
)


def recorder(context: LaunchContext) -> list:
    """MCAP bag (zstd chunks) of all topics except RGB streams, sim model poses and generated views.

    Bore IR stays full rate for detector replay. Same in sim and field.
    """
    if context.launch_configurations["record"] != "true":
        return [LogInfo(msg=["companion: bag recording disabled (record:=false)"])]
    cfg = context.launch_configurations
    stamp = cfg["bag_stamp"] or time.strftime("%Y-%m-%d_%H-%M-%S")
    out = str(Path(cfg["bag_dir"]) / stamp)
    cmd = [
        "ros2",
        "bag",
        "record",
        "--storage",
        "mcap",
        "--output",
        out,
        "--storage-preset-profile",
        "zstd_fast",
        "--all-topics",
        "--exclude-topics",
        *_BAG_EXCLUDE,
    ]
    if context.launch_configurations["config"] == "sim":
        cmd.append("--use-sim-time")
    return [
        LogInfo(msg=[f"companion: bag {out}"]),
        # Outlives the goal servers' 50 s window so the bag closes with its footer.
        ExecuteProcess(cmd=cmd, output="screen", sigterm_timeout="60"),
    ]


def field_node(*, hold: bool = True, **kwargs: object) -> Node:
    """Required field node: respawn on crash so a single death does not end the stack.

    Every node takes the sim clock when ``config`` is sim. By default each node is
    held on SIGINT until the goal servers exit; pass ``hold=False`` for the goal
    servers themselves and nodes that call ``install_shutdown_hold`` directly.
    """
    kwargs.setdefault("output", "screen")
    kwargs.setdefault("respawn", True)
    kwargs.setdefault("respawn_delay", 2.0)
    if hold:
        kwargs.setdefault("prefix", WRAPPER_PREFIX)
        kwargs.setdefault("sigterm_timeout", _HOLD_TIMEOUT)
    parameters = list(kwargs.get("parameters") or [])
    parameters.append(_use_sim_time())
    kwargs["parameters"] = parameters
    return Node(**kwargs)


SLOTS = {
    "beacon_detector": {
        "package": "evader_perception",
        "executable": "beacon_detector",
        "namespace": "uav",
        "remappings": [
            ("image_raw", "/uav/bore_ir/image_raw"),
            ("camera_info", "/uav/bore_ir/camera_info"),
            ("observation", "/uav/beacon/observation"),
        ],
    },
    "ugv_estimator": {
        "package": "evader_estimation",
        "executable": "ugv_estimator",
        "namespace": "ugv",
        "remappings": [],
    },
}


def slot_node(
    slot: str,
    parameters: list,
    package: str | None = None,
    executable: str | None = None,
    **kwargs: object,
) -> Node:
    """One companion node by slot. package/executable swap the program; name, namespace, remaps stay."""
    s = SLOTS[slot]
    return field_node(
        package=package or s["package"],
        executable=executable or s["executable"],
        name=slot,
        namespace=s["namespace"],
        parameters=parameters,
        remappings=s["remappings"],
        **kwargs,
    )


def generate_launch_description() -> LaunchDescription:
    """Build the companion launch description."""
    config = LaunchConfiguration("config")
    share = FindPackageShare("evader_companion")
    params = PathJoinSubstitution([share, "config", "companion.yaml"])
    router = PathJoinSubstitution([share, "config", "mavlink-router", [config, ".conf"]])

    def mavros(vehicle: str) -> Node:
        return field_node(
            package="mavros",
            executable="mavros_node",
            name="mavros",
            namespace=vehicle,
            parameters=[
                params,
                PathJoinSubstitution([share, "config", "mavros", f"{vehicle}.yaml"]),
            ],
        )

    def operator_ui(context: LaunchContext) -> list:
        """Browser operator console and FPV publisher. Sim remaps rover RC to SITL UDP."""
        cfg = context.launch_configurations["config"]
        bridge_args = ["--host", "0.0.0.0", "--port", "8090"]
        if cfg == "sim":
            bridge_args += [
                "--gz-controls",
                "--gz-controls-host",
                "127.0.0.1",
                "--gz-controls-port",
                "8091",
                "--rover-rc-backend",
                "udp",
                "--rover-rc-udp-host",
                "127.0.0.1",
                "--rover-rc-udp-port",
                "5511",
            ]
        else:
            bridge_args += ["--rover-rc-backend", "radio", "--rover-rc-device", ""]
        op_params = {
            "follow_rover.duration_s": float(context.launch_configurations["follow_duration_s"]),
        }
        return [
            field_node(
                package="evader_operator",
                executable="operator_bridge",
                name="operator_bridge",
                arguments=bridge_args,
                parameters=[op_params],
                hold=False,
                # SIGINT holds the page until the goal servers exit. SIGTERM is this
                # window, the same one the quad server uses to finish LAND.
                sigterm_timeout=_HOLD_TIMEOUT,
            ),
            field_node(
                package="evader_operator",
                executable="fpv",
                name="fpv",
                parameters=[
                    params,
                    {"down_reliable": context.launch_configurations["fpv_reliable"] == "true"},
                ],
                hold=False,
                sigterm_timeout=_HOLD_TIMEOUT,
            ),
        ]

    def rover_view_nodes(context: LaunchContext) -> list:
        """Beacon detector and rover estimator."""
        return [
            slot_node("beacon_detector", [params]),
            slot_node("ugv_estimator", [params]),
        ]

    def debug_view(context: LaunchContext) -> list:
        """Developer views: the IR reproduction and semantic image, the /_debug views, Foxglove."""
        node_params: list = [params]
        if context.launch_configurations["debug"] != "true":
            return []
        out: list = [
            field_node(
                package="evader_perception",
                executable="bore_debug_view",
                name="bore_debug_view",
                namespace="uav",
                parameters=node_params,
            ),
            field_node(
                package="evader_estimation",
                executable="foxglove_debug",
                name="foxglove_debug",
                namespace="companion",
                parameters=node_params,
            ),
        ]
        if context.launch_configurations["foxglove"] == "true":
            out.append(
                field_node(
                    package="foxglove_bridge",
                    executable="foxglove_bridge",
                    name="foxglove_bridge",
                    # include_hidden: the foxglove_debug views are on hidden /_debug/ topics.
                    parameters=[
                        params,
                        {
                            "port": 8765,
                            "include_hidden": True,
                            "capabilities": [
                                "clientPublish",
                                "services",
                                "connectionGraph",
                                "assets",
                            ],
                        },
                    ],
                )
            )
        return out

    def guidance_nodes(context: LaunchContext) -> list:
        """Quad and rover goal servers (each hosts its vehicle's DescriptionNode)."""
        return [
            field_node(
                package="evader_guidance",
                executable="uav_goal_server",
                name="goal_server",
                namespace="uav",
                parameters=[params, {"robot": context.launch_configurations["quad_model"]}],
                hold=False,
                # shutdown_land waits for disarm while the process is still up.
                sigterm_timeout=_HOLD_TIMEOUT,
            ),
            field_node(
                package="evader_guidance",
                executable="ugv_goal_server",
                name="goal_server",
                namespace="ugv",
                parameters=[params, {"robot": rover_model(context)}],
                hold=False,
            ),
        ]

    # Every node added here takes `parameters=[params]`.
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config", choices=["sim", "field"], description="Environment config: sim or field"
            ),
            DeclareLaunchArgument(
                "record",
                default_value=_env("EVADER_ROS_RECORD", "true"),
                choices=["true", "false"],
                description="Record a bag of the companion's topics",
            ),
            DeclareLaunchArgument(
                "bag_dir",
                default_value=_env("EVADER_ROS_BAG_DIR", "/log"),
                description="Folder for the bag",
            ),
            DeclareLaunchArgument(
                "bag_stamp",
                default_value=_env("EVADER_ROS_RUN_ID", ""),
                description="Run id in the bag name; empty uses the time at launch",
            ),
            DeclareLaunchArgument(
                "rover_model",
                default_value=_env("EVADER_ROS_ROVER_MODEL", ""),
                description=(
                    "Rover registry name for the detector and estimator "
                    "(evadersim_rover, evadersim_rover_heavy); empty keeps the config's"
                ),
            ),
            DeclareLaunchArgument(
                "quad_model",
                default_value=_env("EVADER_ROS_QUAD_MODEL", ""),
                description=(
                    "Quad description in evader_description (evadersim_quad): published on "
                    "/uav/robot_description and the source of the camera mounts; empty uses "
                    "config/mounts/<config>.yaml"
                ),
            ),
            DeclareLaunchArgument(
                "fpv_reliable",
                default_value="true"
                if os.environ.get("EVADER_ROS_PROC_ID", "") == "sim"
                else "false",
                description="Reliable bore camera feed into the FPV node (operator sim session)",
            ),
            DeclareLaunchArgument(
                "debug",
                default_value=os.environ.get("EVADER_ROS_DEBUG", "false"),
                choices=["true", "false"],
                description="Run debug nodes (bore_debug_view, foxglove_debug, foxglove_bridge)",
            ),
            DeclareLaunchArgument(
                "foxglove",
                default_value="true",
                choices=["true", "false"],
                description="Run foxglove_bridge on port 8765 (it sends only what a client subscribes to)",
            ),
            DeclareLaunchArgument(
                "follow_duration_s",
                default_value="3600.0",
                description="FollowRover duration_s for operator-started follows",
            ),
            LogInfo(msg=["companion: config ", config, " params ", params]),
            OpaqueFunction(function=gz_bridge),
            ExecuteProcess(
                cmd=[*_HOLD_CMD, "mavlink-routerd", "-c", router],
                output="screen",
                sigterm_timeout=_HOLD_TIMEOUT,
            ),
            mavros("uav"),
            mavros("ugv"),
            OpaqueFunction(function=mounts),
            OpaqueFunction(function=recorder),
            OpaqueFunction(function=operator_ui),
            OpaqueFunction(function=rover_view_nodes),
            OpaqueFunction(function=rover_description),
            OpaqueFunction(function=quad_description),
            OpaqueFunction(function=debug_view),
            field_node(
                package="evader_estimation",
                executable="companion_health",
                name="health",
                namespace="companion",
                parameters=[params],
            ),
            OpaqueFunction(function=guidance_nodes),
        ]
    )
