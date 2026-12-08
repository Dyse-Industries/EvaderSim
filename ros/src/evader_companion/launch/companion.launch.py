#!/usr/bin/env python
"""Companion graph. Sim and field differ only by the config file."""

import time
from pathlib import Path

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def mounts(context: LaunchContext) -> list:
    """Static camera mounts for this config. The field mounts are not measured yet."""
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
                parameters=[
                    context.perform_substitution(
                        PathJoinSubstitution(
                            [FindPackageShare("evader_companion"), "config", [name, ".yaml"]]
                        )
                    )
                ],
            )
        )
    return out


def rover_model(context: LaunchContext) -> str:
    """The rover_model argument, else the estimator's rover_model in the config yaml, else ""."""
    arg = context.launch_configurations["rover_model"]
    if arg:
        return arg
    name = context.launch_configurations["config"]
    path = Path(get_package_share_directory("evader_companion")) / "config" / f"{name}.yaml"
    with path.open() as f:
        cfg = yaml.safe_load(f) or {}
    node = cfg.get("/ugv/ugv_estimator") or {}
    return str((node.get("ros__parameters") or {}).get("rover_model") or "")


def rover_description(context: LaunchContext) -> list:
    """Publish the rover's URDF on /ugv/robot_description and its links on TF (ugv/*).

    The URDF is the file Gazebo spawns (evader_description). Joint states are all zero
    (wheels straight, not spinning): nothing measures them in the sim or the field. The
    estimator's map -> ugv/base_link transform places the rover.
    """
    model = rover_model(context)
    if not model:
        return [LogInfo(msg=["companion: no rover_model, so no /ugv/robot_description"])]
    try:
        share = Path(get_package_share_directory("evader_description"))
    except PackageNotFoundError:
        return [LogInfo(msg=["companion: evader_description not installed (rebuild the image)"])]
    path = share / "models" / model / "model.urdf"
    if not path.is_file():
        return [LogInfo(msg=[f"companion: no description for rover_model {model} ({path})"])]
    name = context.launch_configurations["config"]
    params = str(Path(get_package_share_directory("evader_companion")) / "config" / f"{name}.yaml")
    return [
        LogInfo(msg=[f"companion: /ugv/robot_description from {path}"]),
        field_node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            namespace="ugv",
            parameters=[params, {"robot_description": path.read_text(), "frame_prefix": "ugv/"}],
        ),
        field_node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            name="joint_state_publisher",
            namespace="ugv",
            parameters=[params],
        ),
    ]


# RGB image streams omitted from bags (operator/FPV still use them live on ROS).
_BAG_EXCLUDE_RGB = (
    "/uav/bore_rgb/image_raw",
    "/uav/fwd_rgb/image_raw",
    "/uav/fpv/bore_rgb",
    "/uav/fpv/mux_rgb",
    "/sim/overview/image_raw",
)


def recorder(context: LaunchContext) -> list:
    """MCAP+zstd bag of all topics except RGB image streams, in <bag_dir>/<date-time>_<label>.

    Bore IR stays full rate for detector replay. Same in sim and field.
    """
    if context.launch_configurations["record"] != "true":
        return [LogInfo(msg=["companion: bag recording disabled (record:=false)"])]
    cfg = context.launch_configurations
    stamp = cfg["bag_stamp"] or time.strftime("%Y-%m-%d_%H-%M-%S")
    out = str(Path(cfg["bag_dir"]) / f"{stamp}_{cfg['bag_label']}")
    cmd = [
        "ros2",
        "bag",
        "record",
        "--storage",
        "mcap",
        "--output",
        out,
        "--compression-mode",
        "file",
        "--compression-format",
        "zstd",
        "--all-topics",
        "--exclude-topics",
        *_BAG_EXCLUDE_RGB,
    ]
    if context.launch_configurations["config"] == "sim":
        cmd.append("--use-sim-time")
    return [
        LogInfo(msg=[f"companion: bag {out}"]),
        ExecuteProcess(cmd=cmd, output="screen"),
    ]


def field_node(**kwargs: object) -> Node:
    """Required field node: respawn on crash so a single death does not end the stack."""
    kwargs.setdefault("output", "screen")
    kwargs.setdefault("respawn", True)
    kwargs.setdefault("respawn_delay", 2.0)
    return Node(**kwargs)


def generate_launch_description() -> LaunchDescription:
    """Build the companion launch description."""
    config = LaunchConfiguration("config")
    share = FindPackageShare("evader_companion")
    params = PathJoinSubstitution([share, "config", [config, ".yaml"]])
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
        """Browser operator console and FPV publisher. Sim remaps car RC to SITL UDP."""
        cfg = context.launch_configurations["config"]
        bridge_args = ["--host", "0.0.0.0", "--port", "8090"]
        if cfg == "sim":
            bridge_args += [
                "--gz-controls",
                "--gz-controls-host",
                "127.0.0.1",
                "--gz-controls-port",
                "8091",
                "--car-rc-backend",
                "udp",
                "--car-rc-udp-host",
                "127.0.0.1",
                "--car-rc-udp-port",
                "5511",
            ]
        else:
            bridge_args += ["--car-rc-backend", "radio", "--car-rc-device", ""]
        return [
            field_node(
                package="evader_operator",
                executable="operator_bridge",
                name="operator_bridge",
                arguments=bridge_args,
            ),
            field_node(
                package="evader_operator",
                executable="fpv",
                name="fpv",
                parameters=[
                    params,
                    {"down_reliable": context.launch_configurations["fpv_reliable"] == "true"},
                ],
            ),
        ]

    def car_view_nodes(context: LaunchContext) -> list:
        """Beacon detector and car estimator. A non-empty rover_model argument replaces the yaml's."""
        rover = context.launch_configurations["rover_model"]
        node_params: list = [params]
        if rover:
            node_params.append({"rover_model": rover})
        return [
            field_node(
                package="evader_perception",
                executable="beacon_detector",
                name="beacon_detector",
                namespace="uav",
                parameters=node_params,
                remappings=[
                    ("image_raw", "/uav/bore_ir/image_raw"),
                    ("camera_info", "/uav/bore_ir/camera_info"),
                    ("observation", "/uav/beacon/observation"),
                ],
            ),
            field_node(
                package="evader_estimation",
                executable="ugv_estimator",
                name="ugv_estimator",
                namespace="ugv",
                parameters=node_params,
            ),
        ]

    def debug_view(context: LaunchContext) -> list:
        """Developer views: the bore debug image (drawn only while watched) and Foxglove."""
        out: list = [
            field_node(
                package="evader_perception",
                executable="bore_debug_view",
                name="bore_debug_view",
                namespace="uav",
                parameters=[params],
            )
        ]
        if context.launch_configurations["foxglove"] == "true":
            out.append(
                field_node(
                    package="foxglove_bridge",
                    executable="foxglove_bridge",
                    name="foxglove_bridge",
                    parameters=[params, {"port": 8765}],
                )
            )
        return out

    # Every node added here takes `parameters=[params]`.
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config", choices=["sim", "field"], description="Environment config: sim or field"
            ),
            DeclareLaunchArgument(
                "record",
                default_value="true",
                choices=["true", "false"],
                description="Record a bag of the companion's topics",
            ),
            DeclareLaunchArgument(
                "bag_dir", default_value="/log", description="Folder for the bag"
            ),
            DeclareLaunchArgument(
                "bag_stamp",
                default_value="",
                description="Date and time in the bag name; empty uses the time at launch",
            ),
            DeclareLaunchArgument(
                "bag_label",
                default_value="companion",
                description="Run and case in the bag name, e.g. track_air_ground__n3_e0_h0",
            ),
            DeclareLaunchArgument(
                "rover_model",
                default_value="",
                description=(
                    "Rover registry name for the detector and estimator "
                    "(evadersim_rover, evadersim_rover_heavy); empty keeps the config's"
                ),
            ),
            DeclareLaunchArgument(
                "fpv_reliable",
                default_value="false",
                description="Reliable bore camera feed into the FPV node (operator sim session)",
            ),
            DeclareLaunchArgument(
                "foxglove",
                default_value="true",
                choices=["true", "false"],
                description="Run foxglove_bridge on port 8765 (it sends only what a client subscribes to)",
            ),
            DeclareLaunchArgument(
                "mission",
                default_value="follow_car",
                description="Boot mission: follow_car or none",
            ),
            DeclareLaunchArgument(
                "follow_duration_s",
                default_value="3600.0",
                description="FollowCar duration_s when mission is follow_car",
            ),
            LogInfo(msg=["companion: config ", config, " params ", params]),
            ExecuteProcess(cmd=["mavlink-routerd", "-c", router], output="screen"),
            mavros("uav"),
            mavros("ugv"),
            OpaqueFunction(function=mounts),
            OpaqueFunction(function=recorder),
            OpaqueFunction(function=operator_ui),
            OpaqueFunction(function=car_view_nodes),
            OpaqueFunction(function=rover_description),
            OpaqueFunction(function=debug_view),
            field_node(
                package="evader_estimation",
                executable="run_stats",
                name="run_stats",
                namespace="companion",
                parameters=[params],
            ),
            field_node(
                package="evader_estimation",
                executable="companion_health",
                name="health",
                namespace="companion",
                parameters=[params],
            ),
            field_node(
                package="evader_guidance",
                executable="uav_setpoint_controller",
                name="setpoint_controller",
                namespace="uav",
                parameters=[params],
            ),
            field_node(
                package="evader_guidance",
                executable="uav_goal_server",
                name="goal_server",
                namespace="uav",
                parameters=[params],
            ),
            field_node(
                package="evader_guidance",
                executable="uav_mission",
                name="mission",
                namespace="uav",
                parameters=[
                    params,
                    {
                        "mission": LaunchConfiguration("mission"),
                        "follow_car.duration_s": ParameterValue(
                            LaunchConfiguration("follow_duration_s"), value_type=float
                        ),
                    },
                ],
            ),
        ]
    )
